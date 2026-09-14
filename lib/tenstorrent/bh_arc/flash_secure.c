/*
 * Copyright (c) 2026 Tenstorrent AI ULC
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/* Hardware write protection for the SPI flash.
 *
 * Blackhole has no fence between a tenant and the SPI controller: anything
 * with PCIe access or a Tensix core can drive it over the NOC and rewrite the
 * firmware. The flash chip itself is the only thing that can say no, so the
 * owner sets a password on it and closes the array before handing the machine
 * over, and opens it again with that password to update the firmware.
 *
 * Everything below FLASH_LOCK_BOUNDARY is protected as one unit. Above it is
 * the region the firmware keeps writing while the machine is rented out, and
 * a tenant can write there too; nothing up there is trusted.
 */

#include <errno.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#if defined(CONFIG_BOOTLOADER_MCUBOOT)
#include <zephyr/dfu/mcuboot.h>
#endif

#include <tenstorrent/msgqueue.h>
#include <tenstorrent/smc_msg.h>

#include "cloud_ready.h"
#include "flash_secure.h"
#include "flash_secure_parts.h"
#include "flash_secure_xfer.h"
#include "init.h"
#include "telemetry.h"

LOG_MODULE_REGISTER(flash_secure, CONFIG_TT_APP_LOG_LEVEL);

#define PASSWORD_LEN 8

/** @brief Blocks above the boundary sampled during a probe.
 *
 * The region above the boundary is meant to stay writable. Walking all of it
 * would cost as much as the part below, so a probe checks the first few,
 * which is where a mistake in the map would show up.
 */
#define BLOCKS_SAMPLED_ABOVE 4

/** @name FLASH_SECURE exit codes
 * @{
 */
/** @brief The chip did not answer. */
#define FLASH_SECURE_ERR_IO            1
/** @brief The chip is not one this firmware can protect. */
#define FLASH_SECURE_ERR_UNSUPPORTED   2
/** @brief The password was not accepted, or is not one we will set. */
#define FLASH_SECURE_ERR_PASSWORD      3
/** @brief Refused: the image is unconfirmed, the part is not provisionable,
 * or a block would not take protection.
 */
#define FLASH_SECURE_ERR_REFUSED       4
/** @brief The chip already has a password set. */
#define FLASH_SECURE_ERR_PROVISIONED   5
/** @brief The request did not carry the confirmation value. */
#define FLASH_SECURE_ERR_MAGIC         6
/** @brief The chip has no password set, so there is nothing to open or close. */
#define FLASH_SECURE_ERR_STATE         7
/** @} */

BUILD_ASSERT(FLASH_LOCK_BOUNDARY % FLASH_LOCK_BLOCK_SIZE == 0,
	     "the lock boundary has to fall on a protection block");

#if DT_NODE_EXISTS(DT_NODELABEL(lockbnd))
BUILD_ASSERT(PARTITION_SIZE(lockbnd) == FLASH_LOCK_BLOCK_SIZE,
	     "the guard partition has to be exactly one protection block");
BUILD_ASSERT(PARTITION_OFFSET(storage) >= FLASH_LOCK_BOUNDARY + FLASH_LOCK_BLOCK_SIZE,
	     "storage has to start above the guard, not share a block with it");
/* DT_SIZE_M is a devicetree source spelling, not a C one. */
#define SMALLEST_DEVICE_WE_WOULD_FIT (16U * 1024U * 1024U)
BUILD_ASSERT(PARTITION_OFFSET(storage) < SMALLEST_DEVICE_WE_WOULD_FIT,
	     "storage has to start inside the smallest device we would fit");

/* Everything the build writes an image into has to end up inside the
 * protected part of the device, or closing it would leave that image
 * writable by whoever is renting the machine.
 */
#define PARTITION_ENDS_BELOW_BOUNDARY(node) \
	(!DT_NODE_HAS_PROP(node, binary_path) || \
	 DT_REG_ADDR(node) + DT_REG_SIZE(node) <= FLASH_LOCK_BOUNDARY)

#define ASSERT_PARTITION_BELOW_BOUNDARY(node) \
	BUILD_ASSERT(PARTITION_ENDS_BELOW_BOUNDARY(node), \
		     "a partition holding a binary runs past the lock boundary");

DT_FOREACH_CHILD_STATUS_OKAY(DT_PARENT(DT_NODELABEL(lockbnd)), ASSERT_PARTITION_BELOW_BOUNDARY)
#endif

static struct flash_secure_status status = {
	.reason = FLASH_SECURE_REASON_IO_ERROR,
};

static const struct flash_secure_part_ops *ops;

/* Overwrite a copy of the password. Written through a volatile pointer so
 * that the stores are not dropped as dead.
 */
static void zeroize(uint8_t *buf, size_t len)
{
	volatile uint8_t *p = buf;

	while (len-- > 0) {
		*p++ = 0;
	}
}

static bool password_is_settable(const uint8_t pw[PASSWORD_LEN])
{
	uint8_t all_set = 0xFF;
	uint8_t all_clear = 0;

	for (int i = 0; i < PASSWORD_LEN; i++) {
		all_set &= pw[i];
		all_clear |= pw[i];
	}

	/* All ones is what an unprovisioned part holds, and all zeros is what
	 * a caller that forgot to fill the field in sends. Either would be
	 * guessed first.
	 */
	return all_set != 0xFF && all_clear != 0;
}

const struct flash_secure_status *flash_secure_status(void)
{
	return &status;
}

int flash_secure_prepare_writable(void)
{
	if (ops == NULL || ops->prepare_writable == NULL) {
		return 0;
	}

	return ops->prepare_writable();
}

/* Count the protected blocks below the boundary, and sample above it. */
static int survey_locks(uint16_t *below, uint16_t *above)
{
	*below = 0;
	*above = 0;

	for (uint32_t blk = 0; blk < FLASH_LOCK_BLOCKS_BELOW; blk++) {
		bool locked;
		int rc = ops->read_lock(blk * FLASH_LOCK_BLOCK_SIZE, &locked);

		if (rc < 0) {
			return rc;
		}

		if (locked) {
			(*below)++;
		}
	}

	for (uint32_t i = 0; i < BLOCKS_SAMPLED_ABOVE; i++) {
		uint32_t addr = FLASH_LOCK_BOUNDARY + i * FLASH_LOCK_BLOCK_SIZE;
		bool locked;
		int rc = ops->read_lock(addr, &locked);

		if (rc < 0) {
			return rc;
		}

		if (locked) {
			(*above)++;
		}
	}

	return 0;
}

static uint32_t pack_status(const struct flash_secure_status *st)
{
	return ((uint32_t)st->part & 0xF) | ((uint32_t)st->mode_enabled << 4) |
	       ((uint32_t)st->gate_open << 5) | ((uint32_t)st->secure << 6) |
	       ((uint32_t)st->img_confirmed << 7) |
	       (((uint32_t)st->reason & 0xF) << 8) |
	       ((uint32_t)st->provisionable << 12);
}

static bool image_is_confirmed(void)
{
#if defined(CONFIG_BOOTLOADER_MCUBOOT)
	return boot_is_img_confirmed();
#else
	/* Without a bootloader there is nothing to revert to, so there is
	 * nothing to confirm.
	 */
	return true;
#endif
}

static int refresh(void);

int flash_secure_refresh(void)
{
	int rc = refresh();

	/* Readiness is mostly about the flash, so recompute it wherever the
	 * flash state might have moved.
	 */
	cloud_ready_update();

	return rc;
}

static int refresh(void)
{
	struct flash_secure_status next = {0};
	int rc;

	next.img_confirmed = image_is_confirmed();

	rc = flash_secure_read_jedec_id(&next.jedec_id);
	if (rc < 0) {
		next.reason = FLASH_SECURE_REASON_IO_ERROR;
		status = next;
		ops = NULL;
		return rc;
	}

	ops = flash_secure_find_part(next.jedec_id);
	if (ops == NULL) {
		next.reason = FLASH_SECURE_REASON_UNSUPPORTED_PART;
		status = next;
		return 0;
	}

	next.part = ops->id;
	next.provisionable = ops->provisionable;

	if (!ops->supported()) {
		next.reason = FLASH_SECURE_REASON_NO_PASSWORD_SUPPORT;
		status = next;
		return 0;
	}

	rc = ops->read_mode(&next.mode_enabled);
	if (rc < 0) {
		next.reason = FLASH_SECURE_REASON_IO_ERROR;
		status = next;
		return rc;
	}

	if (!next.mode_enabled) {
		/* Nothing has been set on this chip, so there is nothing to
		 * report about the state of it.
		 */
		next.reason = FLASH_SECURE_REASON_NOT_PROVISIONED;
		status = next;
		return 0;
	}

	rc = ops->read_gate(&next.gate_open);
	if (rc == 0) {
		rc = survey_locks(&next.locked_below, &next.locked_above);
	}

	if (rc < 0) {
		next.reason = FLASH_SECURE_REASON_IO_ERROR;
		status = next;
		return rc;
	}

	if (next.gate_open) {
		next.reason = FLASH_SECURE_REASON_GATE_OPEN;
	} else if (next.locked_below != FLASH_LOCK_BLOCKS_BELOW) {
		next.reason = FLASH_SECURE_REASON_COVERAGE;
	} else {
		next.reason = FLASH_SECURE_REASON_NONE;
		next.secure = true;
	}

	status = next;

	return 0;
}

bool flash_secure_write_allowed(uint32_t addr, uint32_t len)
{
	if (!status.secure) {
		return true;
	}

	/* A write is refused on the strength of where it starts, because a
	 * write that starts above the boundary cannot reach below it.
	 */
	return addr >= FLASH_LOCK_BOUNDARY;
}

int flash_secure_boot_probe(void)
{
	int rc = flash_secure_refresh();

	if (rc < 0) {
		LOG_WRN("Could not read the flash protection: %d", rc);
	} else if (ops != NULL) {
		LOG_INF("%s flash, protection %s", ops->name,
			status.secure ? "on" : "off");
	}

	/* A part that was never provisioned is the normal state of a board
	 * that nobody has asked to protect, so only a part that was meant to
	 * be protected and is not counts as a failure.
	 */
	if (status.mode_enabled && !status.secure) {
		record_init_failure(INIT_STAGE_FLASH_SECURE);
	}

	/* The survey has to finish before anything clears the volatile
	 * protection, or it would report what it just changed.
	 */
	(void)flash_secure_prepare_writable();

	UpdateTelemetryFlashSecurity(pack_status(&status));

	return 0;
}

/* ------------------------------------------------------------- handlers --- */

static uint8_t flash_secure_status_handler(const union request *request,
					   struct response *response)
{
	(void)flash_secure_refresh();

	response->data[1] = status.jedec_id;
	response->data[2] = pack_status(&status);
	response->data[3] = status.locked_below |
			    ((uint32_t)status.locked_above << 16);
	/* The same one bit telemetry tag 83 carries, so a caller that reaches
	 * the chip through messages and one that reads telemetry get the same
	 * answer to the same question.
	 */
	response->data[4] = cloud_ready() ? 1 : 0;

	/* Reporting the state is not the same as being in a good one; the
	 * state is in the reply.
	 */
	return 0;
}

/* Common preamble for the three commands that change something. */
static uint8_t require_provisioned(void)
{
	int rc = flash_secure_refresh();

	if (rc < 0) {
		return FLASH_SECURE_ERR_IO;
	}

	if (ops == NULL || status.reason == FLASH_SECURE_REASON_NO_PASSWORD_SUPPORT) {
		return FLASH_SECURE_ERR_UNSUPPORTED;
	}

	if (!status.mode_enabled) {
		return FLASH_SECURE_ERR_STATE;
	}

	return 0;
}

static uint8_t do_open(const uint8_t pw[PASSWORD_LEN])
{
	uint16_t below;
	uint16_t above;
	uint8_t code = require_provisioned();
	int rc;

	if (code != 0) {
		return code;
	}

	if (!status.gate_open) {
		rc = ops->open_gate(pw);
		if (rc < 0) {
			return FLASH_SECURE_ERR_PASSWORD;
		}

		rc = ops->read_gate(&status.gate_open);
		if (rc < 0) {
			return FLASH_SECURE_ERR_IO;
		}

		if (!status.gate_open) {
			return FLASH_SECURE_ERR_PASSWORD;
		}
	}

	rc = ops->unlock_all();
	if (rc < 0) {
		return FLASH_SECURE_ERR_IO;
	}

	rc = survey_locks(&below, &above);
	if (rc < 0) {
		return FLASH_SECURE_ERR_IO;
	}

	if (below != 0) {
		LOG_ERR("%u blocks still protected after unlocking", below);
		return FLASH_SECURE_ERR_REFUSED;
	}

	(void)flash_secure_prepare_writable();
	(void)flash_secure_refresh();

	return 0;
}

static uint8_t do_close(const uint8_t pw[PASSWORD_LEN])
{
	uint8_t code = require_provisioned();
	int rc;

	if (code != 0) {
		return code;
	}

	if (!status.img_confirmed) {
		/* Closing the array over an image the bootloader has not
		 * accepted would leave nothing able to write the trailer, and
		 * nothing able to put the old image back.
		 */
		LOG_ERR("Refusing to close over an unconfirmed image");
		return FLASH_SECURE_ERR_REFUSED;
	}

	if (!status.gate_open) {
		rc = ops->open_gate(pw);
		if (rc < 0) {
			return FLASH_SECURE_ERR_PASSWORD;
		}

		rc = ops->read_gate(&status.gate_open);
		if (rc < 0) {
			return FLASH_SECURE_ERR_IO;
		}

		if (!status.gate_open) {
			return FLASH_SECURE_ERR_PASSWORD;
		}
	}

	for (uint32_t blk = 0; blk < FLASH_LOCK_BLOCKS_BELOW; blk++) {
		uint32_t addr = blk * FLASH_LOCK_BLOCK_SIZE;
		bool locked;

		rc = ops->read_lock(addr, &locked);
		if (rc < 0) {
			return FLASH_SECURE_ERR_IO;
		}

		if (locked) {
			continue;
		}

		rc = ops->lock_block(addr);
		if (rc < 0) {
			return FLASH_SECURE_ERR_IO;
		}

		rc = ops->read_lock(addr, &locked);
		if (rc < 0) {
			return FLASH_SECURE_ERR_IO;
		}

		if (!locked) {
			/* The gate is deliberately left open: a device that
			 * is closed over incomplete protection cannot be
			 * opened again to fix it.
			 */
			LOG_ERR("Block at 0x%08x would not take protection", addr);
			return FLASH_SECURE_ERR_REFUSED;
		}
	}

	rc = ops->close_gate();
	if (rc < 0) {
		return FLASH_SECURE_ERR_IO;
	}

	(void)flash_secure_prepare_writable();
	(void)flash_secure_refresh();

	if (status.gate_open) {
		return FLASH_SECURE_ERR_IO;
	}

	return 0;
}

static uint8_t do_provision(const uint8_t pw[PASSWORD_LEN])
{
	uint8_t readback[PASSWORD_LEN];
	int rc = flash_secure_refresh();
	uint8_t code = 0;

	if (rc < 0) {
		return FLASH_SECURE_ERR_IO;
	}

	if (ops == NULL || status.reason == FLASH_SECURE_REASON_NO_PASSWORD_SUPPORT) {
		return FLASH_SECURE_ERR_UNSUPPORTED;
	}

	if (!status.provisionable) {
		/* The steps that set protection on this part are one-way and
		 * this firmware's constants for it have not been confirmed
		 * against silicon.
		 */
		LOG_ERR("%s is not provisionable by this firmware", ops->name);
		return FLASH_SECURE_ERR_REFUSED;
	}

	if (status.mode_enabled) {
		return FLASH_SECURE_ERR_PROVISIONED;
	}

	if (!password_is_settable(pw)) {
		return FLASH_SECURE_ERR_PASSWORD;
	}

	if (ops->pre_provision != NULL) {
		rc = ops->pre_provision();
		if (rc < 0) {
			return FLASH_SECURE_ERR_IO;
		}
	}

	rc = ops->write_password(pw);
	if (rc < 0) {
		return FLASH_SECURE_ERR_IO;
	}

	rc = ops->read_password(readback);
	if (rc < 0) {
		code = FLASH_SECURE_ERR_IO;
	} else if (memcmp(readback, pw, PASSWORD_LEN) != 0) {
		/* Enabling password mode now would lock the part behind a
		 * password nobody has.
		 */
		LOG_ERR("The password did not read back as written");
		code = FLASH_SECURE_ERR_PASSWORD;
	}
	zeroize(readback, sizeof(readback));

	if (code != 0) {
		return code;
	}

	for (uint32_t blk = 0; blk < FLASH_LOCK_BLOCKS_BELOW; blk++) {
		uint32_t addr = blk * FLASH_LOCK_BLOCK_SIZE;
		bool locked;

		rc = ops->lock_block(addr);
		if (rc < 0) {
			return FLASH_SECURE_ERR_IO;
		}

		rc = ops->read_lock(addr, &locked);
		if (rc < 0) {
			return FLASH_SECURE_ERR_IO;
		}

		if (!locked) {
			LOG_ERR("Block at 0x%08x would not take protection", addr);
			return FLASH_SECURE_ERR_REFUSED;
		}
	}

	/* Everything above is undoable. This is not. */
	rc = ops->enable_mode();
	if (rc < 0) {
		return FLASH_SECURE_ERR_IO;
	}

	rc = ops->read_mode(&status.mode_enabled);
	if (rc < 0 || !status.mode_enabled) {
		LOG_ERR("Password mode did not take");
		return FLASH_SECURE_ERR_IO;
	}

	rc = ops->close_gate();
	if (rc < 0) {
		return FLASH_SECURE_ERR_IO;
	}

	(void)flash_secure_prepare_writable();
	(void)flash_secure_refresh();

	return 0;
}

static uint8_t flash_secure_open_handler(const union request *request,
					 struct response *response)
{
	uint8_t pw[PASSWORD_LEN];
	uint8_t code;

	memcpy(pw, request->flash_secure_password.password, sizeof(pw));
	code = do_open(pw);
	zeroize(pw, sizeof(pw));

	response->data[2] = pack_status(&status);

	return code;
}

static uint8_t flash_secure_close_handler(const union request *request,
					  struct response *response)
{
	uint8_t pw[PASSWORD_LEN];
	uint8_t code;

	memcpy(pw, request->flash_secure_password.password, sizeof(pw));
	code = do_close(pw);
	zeroize(pw, sizeof(pw));

	response->data[2] = pack_status(&status);

	return code;
}

static uint8_t flash_secure_provision_handler(const union request *request,
					      struct response *response)
{
	uint8_t pw[PASSWORD_LEN];
	uint8_t code;

	if (request->flash_secure_provision.confirm != FLASH_SECURE_PROVISION_MAGIC) {
		return FLASH_SECURE_ERR_MAGIC;
	}

	memcpy(pw, request->flash_secure_provision.password, sizeof(pw));
	code = do_provision(pw);
	zeroize(pw, sizeof(pw));

	response->data[2] = pack_status(&status);

	return code;
}

REGISTER_MESSAGE(TT_SMC_MSG_FLASH_SECURE_STATUS, flash_secure_status_handler);
REGISTER_MESSAGE(TT_SMC_MSG_FLASH_SECURE_OPEN, flash_secure_open_handler);
REGISTER_MESSAGE(TT_SMC_MSG_FLASH_SECURE_CLOSE, flash_secure_close_handler);
REGISTER_MESSAGE(TT_SMC_MSG_FLASH_SECURE_PROVISION, flash_secure_provision_handler);
