#
# Copyright 2026, UNSW
#
# SPDX-License-Identifier: GPL-2.0-only
#

declare_platform(firefly-aibox-k3 KernelPlatformFireflyAiboxK3 PLAT_FIREFLY_AIBOX_K3 KernelArchRiscV)

if(KernelPlatformFireflyAiboxK3)
  declare_seL4_arch(riscv64)
  config_set(KernelRiscVPlatform RISCV_PLAT ${KernelPlatform})
  config_set(KernelPlatformFirstHartID FIRST_HART_ID 0)
  config_set(KernelOpenSBIPlatform OPENSBI_PLATFORM "generic")
  list(APPEND KernelDTSList "tools/dts/${KernelPlatform}.dts")
  list(APPEND KernelDTSList "${CMAKE_CURRENT_LIST_DIR}/overlay-${KernelPlatform}.dts")
  # The value for TIMER_FREQUENCY is from the "timebase-frequency" field on
  # the "cpus" node in the AIBOX-K3 device tree.
  # The value for MAX_IRQ comes from the DTS "saplic: interrupt-controller@e0804000" node which says
  # "riscv,num-sources = <512>".
  declare_default_headers(TIMER_FREQUENCY 24000000 MAX_IRQ 512
                          INTERRUPT_CONTROLLER drivers/irq/riscv_aia.h)
else()
  unset(KernelPlatformFirstHartID CACHE)
endif()
