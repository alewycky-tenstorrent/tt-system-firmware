/*
 * Copyright (c) 2026 Tenstorrent AI ULC
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef IRQ_LATENCY_TEST_H
#define IRQ_LATENCY_TEST_H

#include <stdint.h>

#include <tenstorrent/msgqueue.h>

uint8_t irq_latency_test_handler(const struct test_irq_latency_submsg *rqst, struct response *rsp);

#endif
