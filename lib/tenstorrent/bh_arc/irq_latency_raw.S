/*
 * Copyright (c) 2026 Tenstorrent AI ULC
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/arch/arc/v2/aux_regs.h>

/*
 * Minimal interrupt handler for the IRQ latency test. Touches only r0 and
 * memory, so it is valid both as a FIRQ (1 register bank, no automatic save)
 * and as a regular IRQ (hardware already saved r0-r13).
 */
	.section .text.irqlat_raw_isr, "ax", @progbits
	.balign 4
	.global irqlat_raw_isr
	.type irqlat_raw_isr, @function
irqlat_raw_isr:
	st	r0, [irqlat_save_r0]
	lr	r0, [_ARC_V2_TMR1_COUNT]
	st	r0, [irqlat_t1]
	ld	r0, [irqlat_hits]
	add	r0, r0, 1
	st	r0, [irqlat_hits]
	sr	0, [_ARC_V2_AUX_IRQ_HINT]
	ld	r0, [irqlat_save_r0]
	rtie
	.size irqlat_raw_isr, . - irqlat_raw_isr
