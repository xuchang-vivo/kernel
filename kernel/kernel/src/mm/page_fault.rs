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

/// The memory operation which caused a page fault.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) enum PageFaultAccess {
    Read,
    Write,
    Execute,
}

/// The privilege domain in which a page fault occurred.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) enum PageFaultOrigin {
    Kernel,
    User,
}

/// Architecture-independent information needed to handle a page fault.
///
/// Architecture exception handlers must translate their syndrome registers
/// into this representation before entering the memory-management layer.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) struct PageFaultInfo {
    pub address: usize,
    pub access: PageFaultAccess,
    pub origin: PageFaultOrigin,
    /// None when hardware only reports the faulting operation.
    pub cause: Option<PageFaultCause>,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) enum PageFaultCause {
    Translation,
    AccessFlag,
    Permission,
}

#[cfg(paging)]
pub(crate) fn handle_page_fault(
    space: &super::address_space::AddressSpace,
    info: PageFaultInfo,
) -> Result<(), crate::error::Error> {
    space.resolve_fault(info)
}
