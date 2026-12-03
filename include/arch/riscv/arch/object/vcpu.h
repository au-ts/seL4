/*
 * Copyright 2026, UNSW
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#pragma once

#include <config.h>

#ifdef CONFIG_RISCV_EXT_H

struct vcpu {
    /* TCB associated with this VCPU. */
    struct tcb *vcpuTCB;
    // word_t regs[seL4_VCPUReg_Num];
};
typedef struct vcpu vcpu_t;
compile_assert(vcpu_size_correct, sizeof(struct vcpu) <= BIT(VCPU_SIZE_BITS))

/* Performs one off initialisation of VCPU state and structures. Must be
 * called in boot code before any other VCPU functions */
BOOT_CODE void vcpu_boot_init(void);

void vcpu_init(vcpu_t *vcpu);
void vcpu_finalise(vcpu_t *vcpu);
void associateVCPUTCB(vcpu_t *vcpu, tcb_t *tcb);
void dissociateVCPUTCB(vcpu_t *vcpu, tcb_t *tcb);
void vcpu_restore(vcpu_t *cpu);
void vcpu_switch(vcpu_t *cpu);
void vcpu_flush(void);
void vcpu_flush_if_current(tcb_t *tptr);

#endif