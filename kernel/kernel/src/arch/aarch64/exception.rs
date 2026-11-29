// Copyright (c) 2025 vivo Mobile Communication Co., Ltd.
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

use super::{irq, Context, NR_SWITCH};
use crate::{
    arch::aarch64::{disable_local_irq, enable_local_irq},
    mm::page_fault::{PageFaultAccess, PageFaultCause, PageFaultInfo, PageFaultOrigin},
    scheduler::{self, ContextSwitchHookHolder},
    support::sideeffect,
    syscalls::{dispatch_syscall, Context as ScContext},
};
use aarch64_cpu::registers::{ESR_EL1, ESR_EL1::EC::Value as ExceptionClass, FAR_EL1};
use core::{
    arch::{asm, naked_asm},
    mem::offset_of,
    sync::atomic::{compiler_fence, fence, Ordering},
};
use tock_registers::interfaces::Readable;

macro_rules! exception_handler {
    ($name:ident, $cont:path $(, $extra_arg:literal)?) => {
        #[unsafe(no_mangle)]
        #[unsafe(naked)]
        unsafe extern "C" fn $name() -> ! {
            naked_asm!(
                concat!(
                    crate::aarch64_save_context_prologue!(),
                    crate::aarch64_save_context!(),
                    "mov x0, sp\n",
                    $($extra_arg, "\n",)?
                    "
                    bl {cont}
                    mov sp, x0
                    ",
                    crate::aarch64_restore_context!(),
                    crate::aarch64_restore_context_epilogue!(),
                    "
                    eret
                    ",
                ),
                lr = const offset_of!(self::Context, lr),
                stack_size = const core::mem::size_of::<self::Context>(),
                x0 = const offset_of!(Context, x0),
                x2 = const offset_of!(Context, x2),
                x4 = const offset_of!(Context, x4),
                x6 = const offset_of!(Context, x6),
                x8 = const offset_of!(Context, x8),
                x10 = const offset_of!(Context, x10),
                x12 = const offset_of!(Context, x12),
                x14 = const offset_of!(Context, x14),
                x16 = const offset_of!(Context, x16),
                x18 = const offset_of!(Context, x18),
                x20 = const offset_of!(Context, x20),
                x22 = const offset_of!(Context, x22),
                x24 = const offset_of!(Context, x24),
                x26 = const offset_of!(Context, x26),
                x28 = const offset_of!(Context, x28),
                spsr = const offset_of!(Context, spsr),
                elr = const offset_of!(Context, elr),
                v0 = const offset_of!(Context, v0),
                v2 = const offset_of!(Context, v2),
                v4 = const offset_of!(Context, v4),
                v6 = const offset_of!(Context, v6),
                v8 = const offset_of!(Context, v8),
                v10 = const offset_of!(Context, v10),
                v12 = const offset_of!(Context, v12),
                v14 = const offset_of!(Context, v14),
                v16 = const offset_of!(Context, v16),
                v18 = const offset_of!(Context, v18),
                v20 = const offset_of!(Context, v20),
                v22 = const offset_of!(Context, v22),
                v24 = const offset_of!(Context, v24),
                v26 = const offset_of!(Context, v26),
                v28 = const offset_of!(Context, v28),
                v30 = const offset_of!(Context, v30),
                fpcr = const offset_of!(Context, fpcr),
                fpsr = const offset_of!(Context, fpsr),
                cont = sym $cont,
            );
        }
    };
}

exception_handler!(el1_fiq, trap_fiq);

exception_handler!(el1_sync, trap_sync);

exception_handler!(el1_irq, trap_irq);

exception_handler!(el1_error, trap_exception);

macro_rules! unsupported_handler {
    ($name:ident, $msg:expr_2021) => {
        #[unsafe(no_mangle)]
        unsafe extern "C" fn $name() {
            unsafe {
                panic!($msg);
                asm!("b .");
            }
        }
    };
}

unsupported_handler!(el0_not_supported, "el0 is not supported.");

unsupported_handler!(lowerel_not_supported, "lowerel is not supported.");
#[unsafe(naked)]
unsafe extern "C" fn trap_sync() -> ! {
    naked_asm!(
        "
        mov x19, lr
        mov x20, x0
        bl {handle_sync_exception}
        mov sp, x0
        mov x1, x20
        mov lr, x19
        b {might_switch}
        ",
        handle_sync_exception = sym handle_sync_exception,
        might_switch = sym might_switch,
    );
}

extern "C" fn might_switch(to: &mut Context, from: &mut Context) -> usize {
    let to_ptr = to as *mut _;
    let from_ptr = from as *mut _;
    if to_ptr == from_ptr {
        return from_ptr as usize;
    }
    debug_assert_eq!(from.x8, NR_SWITCH);
    let hook_ptr = from.x0 as *mut scheduler::ContextSwitchHookHolder;
    let hook = unsafe { &mut *hook_ptr };
    scheduler::save_context_finish_hook(&mut *hook, from_ptr as usize)
}

fn prepare_for_context_switch(context: &Context) -> usize {
    let hook_ptr = context.x0 as *const ContextSwitchHookHolder;
    let hook = unsafe { &*hook_ptr };
    scheduler::spin_until_ready_to_run(unsafe { hook.next_thread() })
}

// aarch64-cpu exposes ISS as one field. These subfields are specific to aborts.
const ESR_ISS_FSC_MASK: u64 = 0x3f;
const ESR_ISS_WNR: u64 = 1 << 6;

extern "C" fn handle_sync_exception(context: &mut Context) -> usize {
    let esr = ESR_EL1.get();
    let ec = ESR_EL1::EC.read_as_enum(esr);
    let old_sp = context as *const _ as usize;

    if ec == Some(ExceptionClass::SVC64) {
        return handle_svc(context);
    }

    if let Some(fault) = fault_info(esr) {
        panic!("kernel page fault: {fault:x?}\n{context}");
    }
    show_exception(ESR_EL1::EC.read(esr), context);
    old_sp
}

#[cfg(paging)]
mod user;
#[cfg(paging)]
pub use user::run_user;

fn decode_page_fault(
    ec: ExceptionClass,
    iss: u64,
) -> Option<(PageFaultAccess, PageFaultOrigin, PageFaultCause)> {
    let cause = match iss & ESR_ISS_FSC_MASK {
        0x04..=0x07 => PageFaultCause::Translation,
        0x08..=0x0b => PageFaultCause::AccessFlag,
        0x0c..=0x0f => PageFaultCause::Permission,
        _ => return None,
    };
    let access = match ec {
        ExceptionClass::InstrAbortLowerEL | ExceptionClass::InstrAbortCurrentEL => {
            PageFaultAccess::Execute
        }
        ExceptionClass::DataAbortLowerEL | ExceptionClass::DataAbortCurrentEL => {
            if iss & ESR_ISS_WNR != 0 {
                PageFaultAccess::Write
            } else {
                PageFaultAccess::Read
            }
        }
        _ => return None,
    };
    let origin = match ec {
        ExceptionClass::InstrAbortLowerEL | ExceptionClass::DataAbortLowerEL => {
            PageFaultOrigin::User
        }
        _ => PageFaultOrigin::Kernel,
    };
    Some((access, origin, cause))
}

fn fault_info(esr: u64) -> Option<PageFaultInfo> {
    let (access, origin, cause) =
        decode_page_fault(ESR_EL1::EC.read_as_enum(esr)?, ESR_EL1::ISS.read(esr))?;
    let address = FAR_EL1.get() as usize;
    Some(PageFaultInfo {
        // TBI0 ignores the top byte for user translations.
        address: if origin == PageFaultOrigin::User {
            address & 0x00ff_ffff_ffff_ffff
        } else {
            address
        },
        access,
        origin,
        cause: Some(cause),
    })
}

fn handle_svc(context: &mut Context) -> usize {
    let old_sp = context as *const _ as usize;
    if context.x8 == NR_SWITCH {
        return prepare_for_context_switch(context);
    }
    compiler_fence(Ordering::SeqCst);
    let sc = ScContext {
        nr: context.x8,
        args: [
            context.x0, context.x1, context.x2, context.x3, context.x4, context.x5,
        ],
    };
    enable_local_irq();
    context.x0 = dispatch_syscall(&sc);
    disable_local_irq();
    compiler_fence(Ordering::SeqCst);
    old_sp
}

extern "C" fn trap_exception(context: &mut Context) -> usize {
    let sp = context as *const _ as usize;
    let ec = ESR_EL1.read(ESR_EL1::EC);
    show_exception(ec, context);
    sp
}

extern "C" fn trap_irq(context: &mut Context) -> usize {
    let sp = context as *const _ as usize;
    let irq = irq::get_interrupt();
    irq::trigger_irq(irq);
    irq::end_interrupt(irq);
    sp
}

extern "C" fn trap_fiq(context: &mut Context) -> usize {
    let sp = context as *const _ as usize;
    let fiq = irq::get_interrupt();
    if u32::from(fiq) != 1023 {
        irq::trigger_irq(fiq);
    }
    irq::end_interrupt(fiq);
    sp
}

fn show_exception(ec: u64, context: &mut Context) {
    match ec {
        0x00 => panic!("Unknown reason Exceptions\n======== error stack ======== \n{}",context),
        0x01 => panic!("WFI or WFE instruction\n======== error stack ======== \n{}",context),
        0x03 => panic!("MCR or MRC access to CP15a that is not reported using EC 0x00\n======== error stack ======== \n{}",context),
        0x04 => panic!("MCRR or MRRC access to CP15a that is not reported using EC 0x00\n======== error stack ======== \n{}",context),
        0x05 => panic!("MCR or MRC access to CP14a\n======== error stack ======== \n{}",context),
        0x06 => panic!("LDC or STC access to CP14a\n======== error stack ======== \n{}",context),
        0x07 => panic!("Access to SIMD or floating-point registersa, excluding (HCR_EL2.TGE==1) traps\n======== error stack ======== \n{}",context),
        0x08 => panic!("MCR or MRC access to CP10 that is not reported using EC 0x07. This applies only to ID Group trapsd\n======== error stack ======== \n{}",context),
        0x0c => panic!("MRRC access to CP14a\n======== error stack ======== \n{}",context),
        0x0e => panic!("Illegal Execution State\n======== error stack ======== \n{}",context),
        0x11 => panic!("SVC call from Aarch32\n======== error stack ======== \n{}",context),
        0x12 => panic!("HVC instruction execution, when HVC is not disabled\n======== error stack ======== \n{}",context),
        0x13 => panic!("SMC instruction execution, when SMC is not disabled\n======== error stack ======== \n{}",context),
        0x15 => panic!("SVC call from AArch64 state\n======== error stack ======== \n{}",context),
        0x16 => panic!("HVC instruction execution, when HVC is not disabled\n======== error stack ======== \n{}",context),
        0x17 => panic!("SMC instruction execution, when SMC is not disabled\n======== error stack ======== \n{}",context),
        0x18 => panic!("MSR, MRS, or System instruction execution, that is not reported using EC 0x00, 0x01, or 0x07\n======== error stack ======== \n{}",context),
        0x20 => panic!("Instruction Abort from a lower Exception level\n======== error stack ======== \n{}",context),
        0x21 => panic!("Instruction Abort taken without a change in Exception level\n======== error stack ======== \n{}",context),
        0x22 => panic!("Misaligned PC exception\n======== error stack ======== \n{}",context),
        0x24 => panic!(" Data Abort from a lower Exception levelh\n======== error stack ======== \n{}",context),
        0x25 => panic!("Data Abort taken without a change in Exception level\n======== error stack ======== \n{}",context),
        0x26 => panic!("Stack Pointer Alignment exception\n======== error stack ======== \n{}",context),
        0x28 => panic!("Floating-point exception, if supported\n======== error stack ======== \n{}",context),
        0x2C => panic!("Floating-point exception, if supported\n======== error stack ======== \n{}",context),
        0x2F => panic!("SError interrupt\n======== error stack ======== \n{}",context),
        0x30 => panic!("Breakpoint exception from a lower Exception level\n======== error stack ======== \n{}",context),
        0x31 => panic!("Breakpoint exception taken without a change in Exception level\n======== error stack ======== \n{}",context),
        0x32 => panic!("Software Step exception from a lower Exception level\n======== error stack ======== \n{}",context),
        0x33 => panic!("Software Step exception taken without a change in Exception level\n======== error stack ======== \n{}",context),
        0x34 => panic!("Watchpoint exception from a lower Exception level\n======== error stack ======== \n{}",context),
        0x35 => panic!("Watchpoint exception taken without a change in Exception level\n======== error stack ======== \n{}",context),
        0x38 => panic!("BKPT instruction execution\n======== error stack ======== \n{}",context),
        0x3A => panic!("Vector catch exception from AArch32 state\n======== error stack ======== \n{}",context),
        0x3C => panic!("BRK instruction execution\n======== error stack ======== \n{}",context),
        _ => todo!(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use blueos_test_macro::test;

    #[test]
    fn decodes_instruction_page_faults() {
        assert_eq!(
            decode_page_fault(ExceptionClass::InstrAbortLowerEL, 0x04),
            Some((
                PageFaultAccess::Execute,
                PageFaultOrigin::User,
                PageFaultCause::Translation
            ))
        );
        assert_eq!(
            decode_page_fault(ExceptionClass::InstrAbortCurrentEL, 0x0f),
            Some((
                PageFaultAccess::Execute,
                PageFaultOrigin::Kernel,
                PageFaultCause::Permission
            ))
        );
    }

    #[test]
    fn decodes_data_page_fault_access() {
        assert_eq!(
            decode_page_fault(ExceptionClass::DataAbortLowerEL, 0x08),
            Some((
                PageFaultAccess::Read,
                PageFaultOrigin::User,
                PageFaultCause::AccessFlag
            ))
        );
        assert_eq!(
            decode_page_fault(ExceptionClass::DataAbortCurrentEL, 0x0c | ESR_ISS_WNR),
            Some((
                PageFaultAccess::Write,
                PageFaultOrigin::Kernel,
                PageFaultCause::Permission
            ))
        );
    }

    #[test]
    fn rejects_non_page_fault_aborts() {
        assert_eq!(
            decode_page_fault(ExceptionClass::DataAbortCurrentEL, 0x10),
            None
        );
        assert_eq!(decode_page_fault(ExceptionClass::SVC64, 0x04), None);
    }
}
