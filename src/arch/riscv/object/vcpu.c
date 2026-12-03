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
    ARCH_NODE_STATE(riscvKSCurrentVCPU) = NULL;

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

static void vcpu_save(vcpu_t *vcpu)
{
}

void vcpu_restore(vcpu_t *vcpu)
{
}

void vcpu_init(vcpu_t *vcpu)
{

}

void vcpu_switch(vcpu_t *new)
{
    if (likely(ARCH_NODE_STATE(riscvKSCurrentVCPU) != new)) {
        if (unlikely(new != NULL)) {
            if (unlikely(ARCH_NODE_STATE(riscvKSCurrentVCPU) != NULL)) {
                vcpu_save(ARCH_NODE_STATE(riscvKSCurrentVCPU));
            }
            vcpu_restore(new);
            ARCH_NODE_STATE(riscvKSCurrentVCPU) = new;
        }
    }
}

void vcpu_flush(void)
{
    if (ARCH_NODE_STATE(riscvKSCurrentVCPU)) {
        vcpu_save(ARCH_NODE_STATE(riscvKSCurrentVCPU));
        ARCH_NODE_STATE(riscvKSCurrentVCPU) = NULL;
    }
}

void vcpu_flush_if_current(tcb_t *tptr)
{
    if (tptr->tcbArch.tcbVCPU == ARCH_NODE_STATE(riscvKSCurrentVCPU)) {
        vcpu_flush();
    }
}

void associateVCPUTCB(vcpu_t *vcpu, tcb_t *tcb)
{
    if (tcb->tcbArch.tcbVCPU) {
        dissociateVCPUTCB(tcb->tcbArch.tcbVCPU, tcb);
    }
    if (vcpu->vcpuTCB) {
        dissociateVCPUTCB(vcpu, vcpu->vcpuTCB);
    }
    tcb->tcbArch.tcbVCPU = vcpu;
    vcpu->vcpuTCB = tcb;

    if (tcb == NODE_STATE(ksCurThread)) {
        vcpu_switch(vcpu);
    }
}

void dissociateVCPUTCB(vcpu_t *vcpu, tcb_t *tcb)
{
    if (tcb->tcbArch.tcbVCPU != vcpu || vcpu->vcpuTCB != tcb) {
        fail("TCB and VCPU not associated.");
    }
    if (vcpu == ARCH_NODE_STATE(riscvKSCurrentVCPU)) {
        vcpu_flush();
    }
    tcb->tcbArch.tcbVCPU = NULL;
    vcpu->vcpuTCB = NULL;

    // @billn need to sanitise anything like ARM?
}

void vcpu_finalise(vcpu_t *vcpu)
{
    if (vcpu->vcpuTCB) {
        dissociateVCPUTCB(vcpu, vcpu->vcpuTCB);
    }
}

#endif
