/*
 * Copyright (c) 2026 Tenstorrent AI ULC
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/* One bit for a host that is about to hand this machine to a client.
 *
 * The question it answers is "can I start a tenant on this chip", and the
 * answer has to be usable without knowing anything about how Blackhole works.
 * So it is one telemetry tag holding 1 or 0, and 0 is always the safe reading:
 * a firmware that cannot tell, or is too old to have the tag at all, must be
 * read as not ready.
 *
 * What it asserts today is listed in cloud_ready_update(). The list can only
 * grow. That is safe in the direction that matters: a later firmware may
 * refuse a machine this one accepted, never the other way round, so a host
 * that trusts the bit keeps getting stricter checks without changing anything.
 */

#include <stdbool.h>

#include "cloud_ready.h"
#include "init.h"
#include "telemetry.h"

#if defined(CONFIG_TT_BH_ARC_FLASH_SECURE)
#include "flash_secure.h"
#endif

static bool ready;

bool cloud_ready(void)
{
	return ready;
}

void cloud_ready_update(void)
{
	bool flash_secure = false;

	/* Every init stage got where it was going. This is the same test
	 * bh_arc_init_end() uses to decide between kHwInitDone and
	 * kHwInitError, so a chip that is not ready here is one the firmware
	 * already considers to have failed to come up.
	 */
	ready = error_status0 == 0;

#if defined(CONFIG_TT_BH_ARC_FLASH_SECURE)
	const struct flash_secure_status *flash = flash_secure_status();

	flash_secure = flash->secure;

	/* The firmware cannot be rewritten by whoever is renting the chip. */
	ready = ready && flash->secure;

	/* The bootloader has accepted the running image. An unconfirmed image
	 * under a protected array is a chip whose next reset nothing can
	 * resolve: the trailer cannot be written and the old image cannot be
	 * put back.
	 */
	ready = ready && flash->img_confirmed;

	/* Nothing above the lock boundary is protected, so the firmware can
	 * still write the region it has to write while the chip is rented.
	 */
	ready = ready && flash->locked_above == 0;
#else
	/* Without the flash protection there is nothing keeping one tenant's
	 * writes out of the next tenant's firmware.
	 */
	ready = false;
#endif

	UpdateTelemetryFlashSecure(flash_secure);
	UpdateTelemetryCloudReady(ready);
}
