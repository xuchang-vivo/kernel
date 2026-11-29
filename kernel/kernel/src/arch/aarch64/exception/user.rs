// Copyright (c) 2026 vivo Mobile Communication Co., Ltd.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//       http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

use super::*;
use crate::{
    error::{self, Error},
    mm::{address_space::AddressSpace, page_fault::handle_page_fault, PhysicalAddress},
    process::current_process,
};
use aarch64_cpu::registers::{SP_EL0, TPIDRRO_EL0, TPIDR_EL0};
use tock_registers::interfaces::Writeable;

struct UserRun<'a> {
    space: &'a AddressSpace,
    root: PhysicalAddress,
    entry: usize,
    sp: usize,
    tls: u64,
    arg: usize,
    host_sp: u64,
    host_tls: u64,
    host_ro_tls: u64,
    result: Result<usize, Error>,
}

impl UserRun<'_> {
    fn attach(&self) {
        SP_EL0.set(self.sp as u64);
        TPIDR_EL0.set(self.tls);
        TPIDRRO_EL0.set(0);
        // IRQs are masked, and the live run borrows its process's address space.
        unsafe { crate::arch::mmu::switch_user_root(Some(self.root)) };
    }

    fn detach(&mut self) {
        self.sp = SP_EL0.get() as usize;
        self.tls = TPIDR_EL0.get();
        unsafe { crate::arch::mmu::switch_user_root(None) };
        SP_EL0.set(self.host_sp);
        TPIDR_EL0.set(self.host_tls);
        TPIDRRO_EL0.set(self.host_ro_tls);
    }
}

/// Run the current process's prepared RX entry on this thread until it exits
/// or faults. The initial user SP is the top of its prepared stack, and x0 is
/// the caller's argument. Only ExitThread is admitted from EL0.
pub fn run_user(entry: usize, arg: usize) -> Result<usize, Error> {
    let process = current_process().ok_or(error::code::ENOENT)?;
    run_in_space(process.address_space(), entry, arg)
}

pub(super) fn run_in_space(space: &AddressSpace, entry: usize, arg: usize) -> Result<usize, Error> {
    if !entry.is_multiple_of(4) || !crate::arch::local_irq_enabled() || crate::irq::is_in_irq() {
        return Err(error::code::EINVAL);
    }
    let (root, sp) = space.begin_user_run(entry)?;
    let daif = crate::arch::disable_local_irq_save();
    let mut run = UserRun {
        space,
        root,
        entry,
        sp,
        arg,
        tls: 0,
        host_sp: SP_EL0.get(),
        host_tls: TPIDR_EL0.get(),
        host_ro_tls: TPIDRRO_EL0.get(),
        result: Err(error::code::EIO),
    };
    unsafe { enter(&mut run) };
    space.end_user_run();
    crate::arch::enable_local_irq_restore(daif);
    run.result
}

// Keep the EL1 continuation above the hardware exception frame, exclusively
// on the privileged stack. The first word is the trusted UserRun pointer.
// Preserve all AAPCS64 nonvolatile registers, platform x18 and FP state.
#[unsafe(naked)]
unsafe extern "C" fn enter(_: *mut UserRun<'_>) {
    naked_asm!(
        "stp x29, x30, [sp, #-16]!",
        "stp x27, x28, [sp, #-16]!", "stp x25, x26, [sp, #-16]!",
        "stp x23, x24, [sp, #-16]!", "stp x21, x22, [sp, #-16]!",
        "stp x19, x20, [sp, #-16]!", "stp x18, xzr, [sp, #-16]!",
        "stp d8, d9, [sp, #-16]!", "stp d10, d11, [sp, #-16]!",
        "stp d12, d13, [sp, #-16]!", "stp d14, d15, [sp, #-16]!",
        "mrs x1, fpsr", "mrs x2, fpcr", "stp x1, x2, [sp, #-16]!",
        "stp x0, xzr, [sp, #-16]!", "b {prepare}", prepare = sym el0_prepare,
    );
}

#[unsafe(naked)]
unsafe extern "C" fn finish() {
    naked_asm!(
        "add sp, sp, #16",
        "ldp x1, x2, [sp], #16",
        "msr fpsr, x1",
        "msr fpcr, x2",
        "ldp d14, d15, [sp], #16",
        "ldp d12, d13, [sp], #16",
        "ldp d10, d11, [sp], #16",
        "ldp d8, d9, [sp], #16",
        "ldp x18, xzr, [sp], #16",
        "ldp x19, x20, [sp], #16",
        "ldp x21, x22, [sp], #16",
        "ldp x23, x24, [sp], #16",
        "ldp x25, x26, [sp], #16",
        "ldp x27, x28, [sp], #16",
        "ldp x29, x30, [sp], #16",
        "ret",
    );
}

// The word immediately above Context is enter()'s saved UserRun pointer.
exception_handler!(el0_prepare, prepare, "ldr x1, [sp, #{stack_size}]");
exception_handler!(el0_sync, sync, "ldr x1, [sp, #{stack_size}]");
exception_handler!(el0_irq, irq_entry, "ldr x1, [sp, #{stack_size}]");
exception_handler!(el0_fiq, fiq_entry, "ldr x1, [sp, #{stack_size}]");

extern "C" fn prepare(ctx: &mut Context, run: &mut UserRun<'_>) -> usize {
    *ctx = Context::default();
    ctx.elr = run.entry;
    ctx.x0 = run.arg;
    ctx.spsr = 0x340; // EL0t, IRQ enabled, D/A/F masked
    run.attach();
    core::ptr::from_mut(ctx) as usize
}

extern "C" fn sync(ctx: &mut Context, run: &mut UserRun<'_>) -> usize {
    let esr = ESR_EL1.get();
    let fault = fault_info(esr);
    run.detach();
    if let Some(info) = fault {
        match handle_page_fault(run.space, info) {
            Ok(()) => {
                run.attach();
                return core::ptr::from_mut(ctx) as usize;
            }
            Err(e) => run.result = Err(e),
        }
    } else if ESR_EL1::EC.read_as_enum(esr) == Some(ExceptionClass::SVC64)
        && ctx.x8 == blueos_header::syscalls::NR::ExitThread as usize
    {
        run.result = Ok(ctx.x0);
    } else {
        run.result = Err(error::code::EACCES);
    }
    // Resume only the privileged continuation stored by enter().
    ctx.elr = finish as *const () as usize;
    ctx.spsr = 0x345; // EL1h
    core::ptr::from_mut(ctx) as usize
}

extern "C" fn irq_entry(ctx: &mut Context, run: &mut UserRun<'_>) -> usize {
    run.detach();
    let sp = trap_irq(ctx);
    run.attach();
    sp
}

extern "C" fn fiq_entry(ctx: &mut Context, run: &mut UserRun<'_>) -> usize {
    run.detach();
    let sp = trap_fiq(ctx);
    run.attach();
    sp
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{mm::MemFlags, process::ProcessManager, thread};
    use alloc::{boxed::Box, sync::Arc};
    use blueos_test_macro::test;
    use core::sync::atomic::{AtomicBool, Ordering};

    // Position-independent user text. Both data accesses and the exit SVC
    // execute at EL0. A skipped load or store gives a different exit status.
    core::arch::global_asm!(
        ".pushsection .rodata.el0_test, \"a\"",
        ".balign 4", ".global el0_test_begin", "el0_test_begin:",
        "mov x1, #99", "ldr x1, [x0]", "add x1, x1, #42", "str x1, [x0]",
        "ldr x0, [x0]", "mov x8, #{exit}", "svc #0",
        ".global el0_test_end", "el0_test_end:", ".popsection",
        exit = const blueos_header::syscalls::NR::ExitThread as usize,
    );
    unsafe extern "C" {
        static el0_test_begin: u8;
        static el0_test_end: u8;
    }

    #[test]
    fn anonymous_fault_retries_at_el0_and_isolates_bad_access() {
        const TEXT: usize = 0x10000;
        const DATA: usize = 0x20000;
        let manager = ProcessManager::get();
        for writable in [false, true] {
            let child = manager
                .create_process(Arc::downgrade(manager.root_process()))
                .unwrap();
            let space = child.address_space();
            space.init_user_stack(4096).unwrap();
            let begin = &raw const el0_test_begin;
            let len = (&raw const el0_test_end).addr() - begin.addr();
            let image = unsafe { core::slice::from_raw_parts(begin, len) };
            space.install_user_text_page(TEXT, image).unwrap();
            let mut flags = MemFlags::USER | MemFlags::READ;
            if writable {
                flags |= MemFlags::WRITE;
            }
            space.reserve_anonymous(DATA, DATA + 4096, flags).unwrap();

            let done = Arc::new(AtomicBool::new(false));
            let finished = done.clone();
            let worker = thread::Builder::new(thread::Entry::Closure(Box::new(move || {
                let result = run_user(TEXT, DATA);
                assert_eq!(
                    result,
                    if writable {
                        Ok(42)
                    } else {
                        Err(error::code::EACCES)
                    }
                );
                finished.store(true, Ordering::Release);
            })))
            .build();
            assert!(child.add_thread(worker.clone()));
            scheduler::queue_ready_thread(thread::IDLE, worker).unwrap();
            while !done.load(Ordering::Acquire)
                || manager.process_table().get(child.pid()).is_some()
            {
                scheduler::yield_me();
            }
        }
    }
}
