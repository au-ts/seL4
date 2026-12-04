/*
 * Copyright 2020, Data61, CSIRO (ABN 41 687 119 230)
 * Copyright 2015, 2016 Hesham Almatary <heshamelmatary@gmail.com>
 *
 * SPDX-License-Identifier: BSD-2-Clause
 */

#pragma once

#include <sel4/config.h>

typedef enum _object {
    seL4_RISCV_4K_Page = seL4_ModeObjectTypeCount,
    seL4_RISCV_Mega_Page,
    seL4_RISCV_PageTableObject,
#ifdef CONFIG_RISCV_SECOND_STAGE_PT
    seL4_RISCV_RootX4PageTableObject,
#endif
#ifdef CONFIG_RISCV_IOMMU
    seL4_RISCV_IOMMUDDTObject,
    seL4_RISCV_IOMMUDeviceObject,
#endif
#ifdef CONFIG_RISCV_EXT_H
    seL4_RISCV_VCPUObject,
#endif
    seL4_ObjectTypeCount
} seL4_ArchObjectType;

typedef seL4_Word object_t;
