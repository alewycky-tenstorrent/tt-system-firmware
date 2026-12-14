/*
 * Copyright (c) 2026 Tenstorrent AI ULC
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * GPIO interrupt latency measurement (test submessage TT_SUB_MSG_TEST_IRQ_LATENCY).
 *
 * The GPIO interrupt lines (ARC IRQ 78 + n) are the pad input XORed with
 * reset_unit.EXT_INTR_ACTIVE_LOW_POLARITY_L/H, so flipping a polarity bit on a quiet input
 * produces an interrupt edge without driving any pad. Timer 1 runs free at the core clock
 * and timestamps the trigger and the handler.
 */

#include <stdlib.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/irq.h>
#include <zephyr/arch/arc/v2/aux_regs.h>
#include <zephyr/arch/arc/v2/arcv2_irq_unit.h>
#include <zephyr/sw_isr_table.h>
#include <zephyr/sys/sys_io.h>

#include <tenstorrent/msgqueue.h>
#include <tenstorrent/smc_msg.h>

#include "irq_latency_test.h"

#define EXT_INTR_POL_L 0x8003054C
#define EXT_INTR_POL_H 0x80030550
#define GPIO_IRQ_BASE  78
#define NUM_GPIO_IRQS  64

#define MAX_SAMPLES    1024
#define TIMEOUT_CYCLES 80000 /* 100 us at 800 MHz */
#define PROBE_SAMPLES  1000
#define DC_CTRL_FS     BIT(8)
#define TRIGGER_LEVEL  0
#define TRIGGER_PULSE  1

enum irqlat_mode {
	IRQLAT_MODE_PROBE = 0, /* line state at both polarities */
	IRQLAT_MODE_POLL = 1,  /* polarity write -> IRQ_PENDING, interrupts locked */
	IRQLAT_MODE_GPIO = 2,  /* polarity write -> handler */
	IRQLAT_MODE_HINT = 3,  /* AUX_IRQ_HINT write -> handler */
	IRQLAT_MODE_CLOCK = 4, /* return timer 1 and k_cycle_get_32() */
	IRQLAT_MODE_APB = 5,   /* polarity write + read back */
	IRQLAT_MODE_MICRO = 6, /* cost of 8 back-to-back copies of an operation */
	IRQLAT_MODE_REGS = 7,  /* cache and interrupt configuration registers */
};

enum irqlat_variant {
	IRQLAT_SW_TABLE_RIRQ = 0, /* IRQ_CONNECT, priority 1 */
	IRQLAT_SW_TABLE_FIRQ = 1, /* IRQ_CONNECT, priority 0 (1 bank: software save) */
	IRQLAT_DIRECT_RIRQ = 2,   /* IRQ_DIRECT_CONNECT, priority 1 */
	IRQLAT_RAW_RIRQ = 3,      /* assembly handler, priority 1 */
	IRQLAT_RAW_FIRQ = 4,      /* assembly handler, priority 0 */
	IRQLAT_DIRECT_FIRQ = 5,   /* direct ISR, priority 0 (compiler saves what it uses) */
	IRQLAT_NUM_VARIANTS,
};

#define IRQLAT_FLAG_COLD_ICACHE BIT(0)

/* Shared with irq_latency_raw.S */
volatile uint32_t irqlat_t1;
volatile uint32_t irqlat_hits;
volatile uint32_t irqlat_save_r0;

void irqlat_raw_isr(void);
extern void _isr_wrapper(void);

static uint32_t samples[MAX_SAMPLES];

static ALWAYS_INLINE uint32_t now(void)
{
	return z_arc_v2_aux_reg_read(_ARC_V2_TMR1_COUNT);
}

ISR_DIRECT_DECLARE(irqlat_direct_isr)
{
	irqlat_t1 = now();
	irqlat_hits++;
	return 0;
}

static void irqlat_sw_isr(const void *arg)
{
	ARG_UNUSED(arg);
	irqlat_t1 = now();
	irqlat_hits++;
}

static void timer1_start(void)
{
	if (z_arc_v2_aux_reg_read(_ARC_V2_TMR1_LIMIT) != UINT32_MAX) {
		z_arc_v2_aux_reg_write(_ARC_V2_TMR1_CONTROL, 0);
		z_arc_v2_aux_reg_write(_ARC_V2_TMR1_LIMIT, UINT32_MAX);
		z_arc_v2_aux_reg_write(_ARC_V2_TMR1_COUNT, 0);
	}
}

static void icache_invalidate(void)
{
	z_arc_v2_aux_reg_write(_ARC_V2_IC_IVIC, 0);
	__asm__ volatile("nop_s\n nop_s\n nop_s\n" ::: "memory");
}

static void dcache_flush_line(uintptr_t addr)
{
	z_arc_v2_aux_reg_write(_ARC_V2_DC_FLDL, addr);
	while (z_arc_v2_aux_reg_read(_ARC_V2_DC_CTRL) & DC_CTRL_FS) {
	}
}

static volatile uint32_t *vector_entry(unsigned int irq)
{
	return (volatile uint32_t *)z_arc_v2_aux_reg_read(_ARC_V2_IRQ_VECT_BASE) + irq;
}

static void vector_set(unsigned int irq, uint32_t handler)
{
	volatile uint32_t *entry = vector_entry(irq);

	*entry = handler;
	dcache_flush_line((uintptr_t)entry);
	icache_invalidate();
}

static uintptr_t pol_reg(unsigned int gpio)
{
	return gpio < 32 ? EXT_INTR_POL_L : EXT_INTR_POL_H;
}

static uint32_t pol_bit(unsigned int gpio)
{
	return BIT(gpio % 32);
}

static bool irq_pending(void)
{
	/* IRQ_SELECT must already name the line. */
	return z_arc_v2_aux_reg_read(_ARC_V2_IRQ_PENDING) & 1;
}

struct line_state {
	unsigned int irq;
	uint32_t vector;
	struct _isr_table_entry sw;
	uint32_t pol;
};

static struct _isr_table_entry *sw_entry(unsigned int irq)
{
	return (struct _isr_table_entry *)&_sw_isr_table[irq - CONFIG_GEN_IRQ_START_VECTOR];
}

static void line_save(struct line_state *s, unsigned int gpio)
{
	s->irq = GPIO_IRQ_BASE + gpio;
	s->vector = *vector_entry(s->irq);
	s->sw = *sw_entry(s->irq);
	s->pol = sys_read32(pol_reg(gpio));
}

static void line_restore(const struct line_state *s, unsigned int gpio)
{
	z_arc_v2_irq_unit_int_disable(s->irq);
	sys_write32(s->pol, pol_reg(gpio));
	z_arc_v2_irq_unit_trigger_set(s->irq, TRIGGER_LEVEL);
	z_arc_v2_irq_unit_prio_set(s->irq, 1);
	*sw_entry(s->irq) = s->sw;
	vector_set(s->irq, s->vector);
}

static void line_install(unsigned int irq, enum irqlat_variant variant)
{
	struct _isr_table_entry *sw = sw_entry(irq);
	uint32_t vector;

	switch (variant) {
	case IRQLAT_SW_TABLE_RIRQ:
	case IRQLAT_SW_TABLE_FIRQ:
		vector = (uint32_t)&_isr_wrapper;
		sw->arg = NULL;
		sw->isr = irqlat_sw_isr;
		break;
	case IRQLAT_DIRECT_RIRQ:
	case IRQLAT_DIRECT_FIRQ:
		vector = (uint32_t)irqlat_direct_isr;
		break;
	default:
		vector = (uint32_t)irqlat_raw_isr;
		break;
	}
	vector_set(irq, vector);

	z_arc_v2_irq_unit_prio_set(irq,
				   (variant == IRQLAT_SW_TABLE_FIRQ || variant == IRQLAT_RAW_FIRQ ||
				    variant == IRQLAT_DIRECT_FIRQ)
					   ? 0
					   : 1);
}

/*
 * With interrupts locked and the line enabled level-triggered, pick the polarity value
 * that leaves the line inactive. Returns false if the line is active at both.
 */
static bool line_baseline(unsigned int gpio, unsigned int irq, uint32_t *pol_base)
{
	uint32_t pol = sys_read32(pol_reg(gpio));

	z_arc_v2_irq_unit_trigger_set(irq, TRIGGER_LEVEL);
	z_arc_v2_irq_unit_int_enable(irq);
	z_arc_v2_aux_reg_write(_ARC_V2_IRQ_SELECT, irq);

	for (int i = 0; i < 2; i++) {
		sys_write32(pol, pol_reg(gpio));
		k_busy_wait(2);
		if (!irq_pending()) {
			*pol_base = pol;
			return true;
		}
		pol ^= pol_bit(gpio);
	}
	return false;
}

static int cmp_u32(const void *a, const void *b)
{
	uint32_t x = *(const uint32_t *)a;
	uint32_t y = *(const uint32_t *)b;

	return (x > y) - (x < y);
}

static void report(struct response *rsp, uint32_t n, uint32_t timeouts, uint32_t spurious)
{
	qsort(samples, n, sizeof(samples[0]), cmp_u32);
	rsp->data[1] = n;
	if (n > 0) {
		rsp->data[2] = samples[0];
		rsp->data[3] = samples[n / 2];
		rsp->data[4] = samples[(n * 9) / 10];
		rsp->data[5] = samples[(n * 99) / 100];
		rsp->data[6] = samples[n - 1];
	}
	rsp->data[7] = MIN(timeouts, 0xFFFF) | MIN(spurious, 0xFFFF) << 16;
}

static uint8_t run_probe(unsigned int gpio, unsigned int irq, struct response *rsp)
{
	uint32_t pol = sys_read32(pol_reg(gpio));
	unsigned int key = irq_lock();

	vector_set(irq, (uint32_t)irqlat_raw_isr);
	z_arc_v2_irq_unit_trigger_set(irq, TRIGGER_LEVEL);
	z_arc_v2_irq_unit_int_enable(irq);
	z_arc_v2_aux_reg_write(_ARC_V2_IRQ_SELECT, irq);

	for (int p = 0; p < 2; p++) {
		uint32_t asserted = 0;

		sys_write32(pol ^ (p ? pol_bit(gpio) : 0), pol_reg(gpio));
		k_busy_wait(2);
		for (int i = 0; i < PROBE_SAMPLES; i++) {
			asserted += irq_pending();
			k_busy_wait(1);
		}
		rsp->data[1 + p] = asserted;
	}

	z_arc_v2_irq_unit_int_disable(irq);
	sys_write32(pol, pol_reg(gpio));
	irq_unlock(key);

	rsp->data[3] = sys_read32(EXT_INTR_POL_L);
	rsp->data[4] = sys_read32(EXT_INTR_POL_H);
	return 0;
}

/* Interrupts locked, line level-triggered and enabled, so IRQ_PENDING follows the line. */
static uint8_t run_poll(unsigned int gpio, unsigned int irq, uint32_t iterations, bool apb,
			struct response *rsp)
{
	uintptr_t reg = pol_reg(gpio);
	uint32_t pol_base, timeouts = 0, n = 0;
	unsigned int key = irq_lock();

	vector_set(irq, (uint32_t)irqlat_raw_isr);
	if (!line_baseline(gpio, irq, &pol_base)) {
		z_arc_v2_irq_unit_int_disable(irq);
		irq_unlock(key);
		return EIO;
	}
	uint32_t pol_trig = pol_base ^ pol_bit(gpio);

	for (uint32_t i = 0; i < iterations; i++) {
		uint32_t t0, t1;

		if (apb) {
			uint32_t v;

			t0 = now();
			sys_write32(pol_trig, reg);
			v = sys_read32(reg);
			/* Loads do not block until used: consume v before the timestamp. */
			__asm__ volatile("mov %0, %0" : "+r"(v));
			t1 = now();
		} else {
			t0 = now();
			sys_write32(pol_trig, reg);
			while (!irq_pending()) {
				if (now() - t0 > TIMEOUT_CYCLES) {
					break;
				}
			}
			t1 = now();
		}

		if (t1 - t0 > TIMEOUT_CYCLES) {
			timeouts++;
		} else {
			samples[n++] = t1 - t0;
		}

		sys_write32(pol_base, reg);
		uint32_t t2 = now();

		while (irq_pending() && now() - t2 < TIMEOUT_CYCLES) {
		}
		k_busy_wait(1);
	}

	z_arc_v2_irq_unit_int_disable(irq);
	irq_unlock(key);
	report(rsp, n, timeouts, 0);
	return 0;
}

static uint8_t run_irq(unsigned int gpio, unsigned int irq, enum irqlat_variant variant,
		       uint32_t flags, uint32_t iterations, bool hint, struct response *rsp)
{
	uintptr_t reg = pol_reg(gpio);
	uint32_t pol_base, timeouts = 0, n = 0;
	unsigned int key = irq_lock();

	line_install(irq, variant);
	if (!line_baseline(gpio, irq, &pol_base)) {
		z_arc_v2_irq_unit_int_disable(irq);
		irq_unlock(key);
		return EIO;
	}
	uint32_t pol_trig = pol_base ^ pol_bit(gpio);

	z_arc_v2_irq_unit_int_disable(irq);
	z_arc_v2_irq_unit_trigger_set(irq, hint ? TRIGGER_LEVEL : TRIGGER_PULSE);
	z_arc_v2_aux_reg_write(_ARC_V2_IRQ_SELECT, irq);
	z_arc_v2_aux_reg_write(_ARC_V2_IRQ_PULSE_CANCEL, 1);
	z_arc_v2_irq_unit_int_enable(irq);
	irq_unlock(key);

	uint32_t hits_start = irqlat_hits;

	for (uint32_t i = 0; i < iterations; i++) {
		uint32_t h0 = irqlat_hits;
		uint32_t t0;
		bool ok = true;

		if (flags & IRQLAT_FLAG_COLD_ICACHE) {
			icache_invalidate();
		}

		t0 = now();
		if (hint) {
			z_arc_v2_aux_reg_write(_ARC_V2_AUX_IRQ_HINT, irq);
		} else {
			sys_write32(pol_trig, reg);
		}
		while (irqlat_hits == h0) {
			if (now() - t0 > TIMEOUT_CYCLES) {
				ok = false;
				break;
			}
		}

		if (ok) {
			samples[n++] = irqlat_t1 - t0;
		} else {
			timeouts++;
		}

		if (!hint) {
			sys_write32(pol_base, reg);
		}
		k_busy_wait(2);
	}

	uint32_t hits = irqlat_hits - hits_start;

	z_arc_v2_irq_unit_int_disable(irq);
	report(rsp, n, timeouts, hits > n ? hits - n : 0);
	return 0;
}

#define REP8(x) x x x x x x x x

/* Cycles for 8 copies of the operation selected by variant; variant 0 is empty. */
static uint32_t micro_once(unsigned int variant)
{
	static volatile uint32_t mem;
	uint32_t t0, t1, acc = 0;

	switch (variant) {
	case 0:
		t0 = now();
		break;
	case 1:
		t0 = now();
		REP8(acc ^= z_arc_v2_aux_reg_read(_ARC_V2_AUX_IRQ_ACT);)
		break;
	case 2:
		t0 = now();
		REP8(acc ^= z_arc_v2_aux_reg_read(_ARC_V2_ICAUSE);)
		break;
	case 3:
		t0 = now();
		REP8(acc ^= z_arc_v2_aux_reg_read(_ARC_V2_AUX_IRQ_HINT);)
		break;
	case 4:
		t0 = now();
		REP8(acc ^= z_arc_v2_aux_reg_read(_ARC_V2_IRQ_PENDING);)
		break;
	case 5:
		t0 = now();
		REP8(__asm__ volatile("clri %0\n\tseti %0" : "=&r"(acc)::"memory");)
		break;
	case 6:
		t0 = now();
		REP8(acc ^= mem;)
		break;
	case 7:
		t0 = now();
		REP8(__asm__ volatile("st.aw r58,[sp,-4]\n\tld.ab r58,[sp,4]" :: : "memory");)
		break;
	case 8:
		t0 = now();
		REP8(acc ^= z_arc_v2_aux_reg_read(_ARC_V2_TMR1_COUNT);)
		break;
	case 9:
		t0 = now();
		REP8(acc ^= sys_read32(EXT_INTR_POL_L);)
		break;
	default:
		return 0;
	}
	__asm__ volatile("mov %0, %0" : "+r"(acc));
	t1 = now();
	return t1 - t0;
}

static uint8_t run_micro(unsigned int variant, uint32_t iterations, struct response *rsp)
{
	unsigned int key = irq_lock();

	for (uint32_t i = 0; i < iterations; i++) {
		samples[i] = micro_once(variant);
	}
	irq_unlock(key);
	report(rsp, iterations, 0, 0);
	return 0;
}

uint8_t irq_latency_test_handler(const struct test_irq_latency_submsg *rqst, struct response *rsp)
{
	unsigned int gpio = rqst->gpio;
	uint32_t iterations = MIN(rqst->iterations, MAX_SAMPLES);
	struct line_state saved;
	uint8_t ret;

	timer1_start();

	if (rqst->mode == IRQLAT_MODE_CLOCK) {
		rsp->data[1] = now();
		rsp->data[2] = k_cycle_get_32();
		return 0;
	}

	if (rqst->mode == IRQLAT_MODE_REGS) {
		rsp->data[1] = z_arc_v2_aux_reg_read(_ARC_V2_DC_CTRL);
		rsp->data[2] = z_arc_v2_aux_reg_read(0x5E); /* AUX_VOLATILE */
		rsp->data[3] = z_arc_v2_aux_reg_read(0x72); /* D_CACHE_BUILD */
		rsp->data[4] = z_arc_v2_aux_reg_read(0x11); /* IC_CTRL */
		rsp->data[5] = z_arc_v2_aux_reg_read(_ARC_V2_AUX_IRQ_CTRL);
		return 0;
	}

	if (rqst->mode == IRQLAT_MODE_MICRO) {
		return run_micro(rqst->variant, iterations, rsp);
	}

	if (gpio >= NUM_GPIO_IRQS || rqst->variant >= IRQLAT_NUM_VARIANTS) {
		return EINVAL;
	}

	line_save(&saved, gpio);

	switch (rqst->mode) {
	case IRQLAT_MODE_PROBE:
		ret = run_probe(gpio, saved.irq, rsp);
		break;
	case IRQLAT_MODE_POLL:
	case IRQLAT_MODE_APB:
		ret = run_poll(gpio, saved.irq, iterations, rqst->mode == IRQLAT_MODE_APB, rsp);
		break;
	case IRQLAT_MODE_GPIO:
	case IRQLAT_MODE_HINT:
		ret = run_irq(gpio, saved.irq, rqst->variant, rqst->flags, iterations,
			      rqst->mode == IRQLAT_MODE_HINT, rsp);
		break;
	default:
		ret = EINVAL;
		break;
	}

	line_restore(&saved, gpio);
	return ret;
}
