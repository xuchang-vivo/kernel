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
use crate::mm::{
    kernel_phys_to_virt,
    page_fault::{PageFaultAccess, PageFaultCause, PageFaultInfo, PageFaultOrigin},
    paging::mapper::FrameInit,
    CachePolicy, MemAttribute, MemType, VirtualAddress,
};

impl AddressSpace {
    /// Reserve user-readable anonymous data. Physical frames are allocated on first access.
    pub fn reserve_anonymous(
        &self,
        start: usize,
        end: usize,
        flags: MemFlags,
    ) -> Result<(), error::Error> {
        if flags != (MemFlags::USER | MemFlags::READ)
            && flags != (MemFlags::USER | MemFlags::READ | MemFlags::WRITE)
        {
            return Err(error::code::EINVAL);
        }
        self.validate_range(start, end)?;
        self.state.irqsave_lock().reserve_owned(start, end, flags)
    }

    pub(crate) fn resolve_fault(&self, info: PageFaultInfo) -> Result<(), error::Error> {
        self.state.irqsave_lock().resolve_fault(info)
    }

    /// Prepare one private RX page before starting the user thread.
    pub fn install_user_text_page(&self, start: usize, bytes: &[u8]) -> Result<(), error::Error> {
        let page = PageEntry::PAGE_SIZE;
        let end = start.checked_add(page).ok_or(error::code::EINVAL)?;
        self.validate_range(start, end)?;
        if bytes.is_empty() || bytes.len() > page {
            return Err(error::code::EINVAL);
        }
        let mut state = self.state.irqsave_lock();
        if state.running {
            return Err(error::code::EBUSY);
        }
        let flags = MemFlags::USER | MemFlags::READ | MemFlags::EXECUTE;
        state.reserve_owned(start, end, flags)?;
        if let Err(e) = state.populate(start, start, flags) {
            state.resident.remove(&start);
            state.vmas.remove(&start);
            return Err(e);
        }
        let dest = kernel_phys_to_virt(state.mapper.translate(start).unwrap()).into_raw();
        // The table is quiescent and this page has unique backing.
        unsafe { core::ptr::copy_nonoverlapping(bytes.as_ptr(), dest as *mut u8, bytes.len()) };
        crate::arch::mmu::publish_user_text(dest, page);
        Ok(())
    }

    // One user thread per address space for now. The caller borrows this space
    // until all walks are disabled and stale translations retired on return.
    pub(crate) fn begin_user_run(
        &self,
        entry: usize,
    ) -> Result<(PhysicalAddress, usize), error::Error> {
        let mut state = self.state.irqsave_lock();
        if state.running {
            return Err(error::code::EBUSY);
        }
        let stack = state.user_stack.ok_or(error::code::ENOENT)?;
        let (_, code) = state
            .vmas
            .range(..=entry)
            .next_back()
            .ok_or(error::code::ENOENT)?;
        if !code.contains(entry)
            || !code.flags().contains(MemFlags::USER | MemFlags::EXECUTE)
            || !state.resident.contains_key(&code.start())
            || state.mapper.translate(entry).is_none()
        {
            return Err(error::code::EACCES);
        }
        state.running = true;
        Ok((state.mapper.root_address(), stack.initial_sp()))
    }

    pub(crate) fn end_user_run(&self) {
        self.state.irqsave_lock().running = false;
    }
}

impl<F: FrameAllocator> AddressSpaceState<F> {
    fn reserve_owned(
        &mut self,
        start: usize,
        end: usize,
        flags: MemFlags,
    ) -> Result<(), error::Error> {
        if !start.is_multiple_of(PageEntry::PAGE_SIZE) || !end.is_multiple_of(PageEntry::PAGE_SIZE)
        {
            return Err(error::code::EINVAL);
        }
        let vma = Vma::new(start, end, flags)?;
        if AddressSpace::overlaps(&self.vmas, start, end) {
            return Err(error::code::EEXIST);
        }
        self.vmas.insert(start, vma);
        self.resident.insert(start, alloc::vec::Vec::new());
        Ok(())
    }

    fn resolve_fault(&mut self, info: PageFaultInfo) -> Result<(), error::Error> {
        if info.origin != PageFaultOrigin::User
            || matches!(
                info.cause,
                Some(PageFaultCause::Permission | PageFaultCause::AccessFlag)
            )
        {
            return Err(error::code::EACCES);
        }
        let vma = self
            .vmas
            .range(..=info.address)
            .next_back()
            .map(|(_, v)| *v)
            .filter(|v| v.contains(info.address))
            .ok_or(error::code::ENOENT)?;
        let required = match info.access {
            PageFaultAccess::Read => MemFlags::READ,
            PageFaultAccess::Write => MemFlags::WRITE,
            PageFaultAccess::Execute => return Err(error::code::EACCES),
        };
        if !self.resident.contains_key(&vma.start())
            || vma.flags().contains(MemFlags::EXECUTE)
            || !vma.flags().contains(MemFlags::USER | required)
        {
            return Err(error::code::EACCES);
        }
        let page = info.address & !(PageEntry::PAGE_SIZE - 1);
        if self.mapper.translate(page).is_some() {
            // Another fault may already have installed and published the page.
            return if info.cause == Some(PageFaultCause::Translation) {
                Ok(())
            } else {
                Err(error::code::EACCES)
            };
        }
        self.populate(vma.start(), page, vma.flags())
    }

    fn populate(&mut self, start: usize, page: usize, flags: MemFlags) -> Result<(), error::Error> {
        let pages = self.resident.get_mut(&start).unwrap();
        pages.try_reserve(1).map_err(|_| error::code::ENOMEM)?;
        // Serialized, exclusively reserved VA. Publish only zeroed backing.
        unsafe {
            self.mapper.map_owned_range(
                VirtualAddress::new(page),
                PageEntry::PAGE_SIZE,
                MemAttribute {
                    flags,
                    memory_type: MemType::Normal(CachePolicy::WriteBack),
                },
                FrameInit::Zeroed,
                crate::arch::mmu::sync_kernel_mappings,
            )
        }
        .map_err(|_| error::code::ENOMEM)?;
        pages.push(page);
        Ok(())
    }

    pub(super) fn release_region(&mut self, start: usize) {
        for page in self.resident.remove(&start).unwrap() {
            // All users have stopped. Release only frames owned by this reservation.
            unsafe {
                self.mapper.release_owned_range(
                    VirtualAddress::new(page),
                    PageEntry::PAGE_SIZE,
                    crate::arch::mmu::sync_kernel_mappings,
                )
            };
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mm::paging::first_fit::{tests::Fixture, FrameState};
    use blueos_test_macro::test;

    fn read(address: usize) -> PageFaultInfo {
        PageFaultInfo {
            address,
            access: PageFaultAccess::Read,
            origin: PageFaultOrigin::User,
            cause: Some(PageFaultCause::Translation),
        }
    }

    #[test]
    fn anonymous_fault_rolls_back_and_reclaims_resident_frames() {
        let fixture = Fixture::new([FrameState::Free; 16]);
        let allocator = fixture.frame_allocator();
        let mut state = AddressSpaceState::new(allocator).unwrap();
        let flags = MemFlags::USER | MemFlags::READ;
        state.reserve_owned(0x4000, 0x8000, flags).unwrap();
        let fault = read(0x5123);
        let held = allocator.alloc_owned_frames(14).unwrap();
        let before = allocator.frame_stats().unwrap();
        assert_eq!(state.resolve_fault(fault), Err(error::code::ENOMEM));
        assert_eq!(allocator.frame_stats().unwrap().free, before.free);
        assert!(state.resident[&0x4000].is_empty());
        drop(held);
        assert_eq!(
            state.resolve_fault(PageFaultInfo {
                access: PageFaultAccess::Write,
                ..fault
            }),
            Err(error::code::EACCES)
        );
        assert_eq!(state.resolve_fault(read(0x8000)), Err(error::code::ENOENT));
        state.resolve_fault(fault).unwrap();
        state.resolve_fault(fault).unwrap();
        assert_eq!(&state.resident[&0x4000], &[0x5000]);
        assert!(state.mapper.translate(0x4000).is_none());
        drop(state);
        assert_eq!(allocator.frame_stats().unwrap().free, 16);
    }

    #[test]
    fn simultaneous_translation_faults_share_one_page() {
        use crate::{sync::ConstBarrier, thread};
        use alloc::sync::Arc;
        let space = Arc::new(AddressSpace::new().unwrap());
        space
            .reserve_anonymous(0x4000, 0x5000, MemFlags::USER | MemFlags::READ)
            .unwrap();
        let barrier = Arc::new(ConstBarrier::<2>::new());
        let worker_space = space.clone();
        let worker_barrier = barrier.clone();
        let done = Arc::new(ConstBarrier::<2>::new());
        let worker_done = done.clone();
        let _worker = thread::spawn(move || {
            worker_barrier.wait();
            worker_space.resolve_fault(read(0x4001)).unwrap();
            worker_done.wait();
        })
        .unwrap();
        barrier.wait();
        space.resolve_fault(read(0x4fff)).unwrap();
        done.wait();
        assert_eq!(&space.state.irqsave_lock().resident[&0x4000], &[0x4000]);
        assert!(space.remove(0x4000).is_some());
        assert!(space
            .state
            .irqsave_lock()
            .mapper
            .translate(0x4000)
            .is_none());
    }
}
