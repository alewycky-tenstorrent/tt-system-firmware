/*
 * Copyright (c) 2026 Tenstorrent AI ULC
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef LIB_TENSTORRENT_BH_ARC_CLOUD_READY_H_
#define LIB_TENSTORRENT_BH_ARC_CLOUD_READY_H_

#include <stdbool.h>

/**
 * @brief Whether this chip may be handed to an untrusted tenant
 *
 * One answer to one question, for a host that is about to start a client on
 * this machine. True only when the firmware can assert that nothing this
 * tenant does will reach the next one, and that the chip came up correctly.
 *
 * Cached; reading it costs nothing. @ref cloud_ready_update recomputes it.
 */
bool cloud_ready(void);

/**
 * @brief Recompute readiness and publish it to telemetry
 *
 * Called at the end of init, once every stage has had its say, and again
 * whenever the flash protection state changes.
 */
void cloud_ready_update(void);

#endif /* LIB_TENSTORRENT_BH_ARC_CLOUD_READY_H_ */
