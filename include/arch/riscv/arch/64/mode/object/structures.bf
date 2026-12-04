--
-- Copyright 2020, Data61, CSIRO (ABN 41 687 119 230)
-- Copyright 2015, 2016 Hesham Almatary <heshamelmatary@gmail.com>
-- Copyright 2026, UNSW
--
-- SPDX-License-Identifier: GPL-2.0-only
--

#include <config.h>

---- Default base size: uint64_t
#if (CONFIG_PT_LEVELS == 3)
base 64(39,1)
#else
#error "Only PT_LEVELS == 3 is currently supported on RISCV64"
#endif

-- Including the common structures.bf is necessary because
-- we need the structures to be visible here when building
-- the capType
#include <object/structures_64.bf>

-- frames
block frame_cap {
    field       capFMappedASID      16
    field_high  capFBasePtr         39
#ifdef CONFIG_RISCV_SECOND_STAGE_PT
    field       capFMapType         2
    padding                         7
#else
    padding                         9
#endif

    field       capType             5
    field       capFSize            2
    field       capFVMRights        2
    field       capFIsDevice        1
#ifdef CONFIG_RISCV_SECOND_STAGE_PT
    padding                         13
    field       capFMappedAddress   41
#else
    padding                         15
    field_high  capFMappedAddress   39
#endif
}

-- N-level page table
block page_table_cap {
    field       capPTMappedASID     16
    field_high  capPTBasePtr        39
#ifdef CONFIG_RISCV_SECOND_STAGE_PT
    field       capPTMapType        2
    field       capPTRootX4         1
    padding                         6
#else
    padding                         9
#endif

    field       capType             5
#ifdef CONFIG_RISCV_SECOND_STAGE_PT
    padding                         18
    field       capPTMappedAddress  41
#else
    padding                         19
    field       capPTIsMapped       1
    field_high  capPTMappedAddress  39
#endif
}

#ifdef CONFIG_RISCV_IOMMU
block iommu_cap {
    field_high  capIOMMUBasePtr     39
    padding                         25

    field       capType             5
    padding                         57
    field       capIOMMUDDTLevels   2
}

block iommu_ddt_cap {
    field_high  capDDTIOMMUBasePtr  39
    field       capDDTDeviceID      24
    field       capDDTIsMapped      1

    field       capType             5
    field_high  capDDTBasePtr       39
    padding                         20
}

block iommu_device_cap {
    field_high  capDevBasePtr       39
    padding                         25

    field       capType             5
    padding                         59
}
#endif

-- Cap to the table of ASID pools
block asid_control_cap {
    padding 64

    field   capType     5
    padding             59
}

-- Cap to a pool of ASIDs
block asid_pool_cap {
    padding 64

    field       capType         5
    field       capASIDBase     16
    padding                     6
    field_high  capASIDPool     37
}

-- NB: odd numbers are arch caps (see isArchCap())
tagged_union cap capType {
    -- 5-bit tag caps
    tag null_cap            0
    tag untyped_cap         2
    tag endpoint_cap        4
    tag notification_cap    6
    tag reply_cap           8
    tag cnode_cap           10
    tag thread_cap          12
    tag irq_control_cap     14
    tag irq_handler_cap     16
    tag zombie_cap          18
    tag domain_cap	        20
#ifdef CONFIG_KERNEL_MCS
    tag sched_context_cap   22
    tag sched_control_cap   24
#endif

    -- 5-bit tag arch caps
    tag frame_cap           1
    tag page_table_cap      3
    tag asid_control_cap    11
    tag asid_pool_cap       13
#ifdef CONFIG_RISCV_IOMMU
    tag iommu_cap           5
    tag iommu_ddt_cap       7
    tag iommu_device_cap    9
#endif
#ifdef CONFIG_RISCV_EXT_H
    tag vcpu_cap            15
#endif
}

---- Arch-independent object types

block VMFault {
    field     address           64

    padding                     32
    field     FSR               5
    padding                     7
    field     instructionFault  1
    padding                     15
    field     seL4_FaultType    4
}

-- VM attributes

block vm_attributes {
    padding 32
    padding 31
    field riscvExecuteNever  1
}

---- RISCV-specific object types

-- RISC-V PTE format (priv-1.10) requires MSBs after PPN to be reserved 0s
-- RISC-V supports up to 56 bytes physical addressing.
-- Notice that the ppn field in the next two blocks is not field_high.
-- This means that ppn values are shifted manually in the code before the generated
-- bitfield accessors are used.
-- This is because Sv32 supports up to 34 bits of physical addressing and we
-- cannot return 34-bit values on RISCV-32.  This still affects us here in RISCV64
-- because the vspace source code is the same for both architectures and doing
-- the bit shifting manually only for 32-bit and not 64-bit is counter-intuitive.
block pte {
    padding                10
    field ppn              44
    field sw               2
    field dirty            1
    field accessed         1
    field global           1
    field user             1
    field execute          1
    field write            1
    field read             1
    field valid            1
}

-- RISC-V SATP (priv-1.10) Supervisor Address Translation and Protection
block satp {
    field mode          4
    field asid          16
    field ppn           44
}

#ifdef CONFIG_RISCV_SECOND_STAGE_PT
block asid_entry {
    field       ASID                16
    padding                         48

    field_high  rootPtr             27
#ifdef CONFIG_RISCV_IOMMU
    field_high  deviceHeadPtr       34
#else
    padding                         34
#endif
    field       mapType             2
    padding                         1
}

block iommu_device {
    padding                         25
    field_high  iommuBasePtr        39

    padding                         30
    field_high  nextPtr             34

    padding                         30
    field_high  prevPtr             34

    padding                         5
    field       deviceID            24
    field_high  asidEntryPtr        35
}
#endif

#ifdef CONFIG_RISCV_EXT_H
block vcpu_cap {
    padding                         64

    field      capType              5
    field_high capVCPUPtr           39
    padding                         20
}

block hstatus {
    padding      14
    field hupmm   2
    padding      14
    field vsxl    2
    padding       9
    field vtsr    1
    field vtw     1
    field vtvm    1
    padding       2
    field vgein   6
    padding       2
    field hu      1
    field spvp    1
    field spv     1
    field gva     1
    field vsbe    1
    padding       5
}

block hvip {
    padding      55
    field vseip   1
    padding       2
    field vstip   1
    padding       2
    field vssip   1
    padding       2
}

block hgatp {
    field mode    4
    padding       2
    field vmid   14
    field ppn    44
}
#endif
#include <sel4/arch/shared_types.bf>
