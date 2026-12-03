/*
 * Copyright 2026, UNSW
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include <config.h>

#ifdef CONFIG_RISCV_EXT_H

#include <arch/object/vcpu.h>

#if CONFIG_PT_LEVELS == 3
#define VMID_MAX_BITS 14
#else
#error "Unsupported PT levels"
#endif


BOOT_CODE void vcpu_boot_init(void)
{
    // vcpu_disable(NULL);
    // ARCH_NODE_STATE(armHSCurVCPU) = NULL;
    // ARCH_NODE_STATE(armHSVCPUActive) = false;


    /* Work out this implementation's "VMIDLEN" */
    hgatp_t hgatp = hgatp_new(0 /* PPN */,
                              MASK(VMID_MAX_BITS),
                              0 /* mode */);
    write_hgatp(hgatp.words[0]);
    hgatp.words[0] = read_hgatp();
    write_hgatp(0);

    word_t vmid_bits = ctzl(~(word_t)hgatp_get_vmid(hgatp));
    printf("vcpu_boot_init: VMIDLEN = %lu (%lu VMIDs)\n", vmid_bits, BIT(vmid_bits));
}

#endif
