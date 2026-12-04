/*
 * Copyright 2020, Data61, CSIRO (ABN 41 687 119 230)
 * Copyright 2015, 2016 Hesham Almatary <heshamelmatary@gmail.com>
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#pragma once

#include <config.h>

#ifdef CONFIG_RISCV_SECOND_STAGE_PT
enum riscv_map_type {
    RISCVMapSv39 = 0,
    RISCVMapSv39x4 = 1,
#ifdef CONFIG_RISCV_IOMMU
    RISCVMapFQ = 2,
#endif
};
#endif
