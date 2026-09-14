/*
 * Copyright (c) 2026 Tenstorrent AI ULC
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef LIB_TENSTORRENT_BH_ARC_FLASH_SECURE_H_
#define LIB_TENSTORRENT_BH_ARC_FLASH_SECURE_H_

#include <stdbool.h>
#include <stdint.h>

#include <zephyr/devicetree.h>
#include <zephyr/storage/flash_map.h>

/** @brief The span of flash the chip protects in one step. */
#define FLASH_LOCK_BLOCK_SIZE 0x10000u

/** @brief Everything below this is protected once the array is closed.
 *
 * The same address on every device size we ship. Above it is the region the
 * firmware keeps writing after the array is closed: calibration results and
 * logs.
 *
 * It comes from the flash map, so that adding a partition that runs past it
 * is a build failure rather than a device that cannot be protected. Builds
 * with no flash map of their own, which is to say the tests, get the value
 * the map uses.
 */
#if DT_NODE_EXISTS(DT_NODELABEL(lockbnd))
#define FLASH_LOCK_BOUNDARY PARTITION_OFFSET(lockbnd)
#else
#define FLASH_LOCK_BOUNDARY 0xC00000u
#endif

/** @brief Number of blocks the chip has to protect to cover the boundary. */
#define FLASH_LOCK_BLOCKS_BELOW (FLASH_LOCK_BOUNDARY / FLASH_LOCK_BLOCK_SIZE)

/** @brief The flash parts this firmware knows how to protect. */
enum flash_secure_part {
	FLASH_SECURE_PART_UNKNOWN = 0,
	FLASH_SECURE_PART_MT25Q = 1,
	FLASH_SECURE_PART_MX25U = 2,
	FLASH_SECURE_PART_GD25 = 3,
	FLASH_SECURE_PART_W25Q = 4,
};

/** @brief Why the array is not protected. */
enum flash_secure_reason {
	/** @brief It is. */
	FLASH_SECURE_REASON_NONE = 0,
	/** @brief The chip is not one this firmware knows. */
	FLASH_SECURE_REASON_UNSUPPORTED_PART = 1,
	/** @brief The chip has no password protection to use. */
	FLASH_SECURE_REASON_NO_PASSWORD_SUPPORT = 2,
	/** @brief No password has been set on this chip. */
	FLASH_SECURE_REASON_NOT_PROVISIONED = 3,
	/** @brief A password has been set, but the array is open. */
	FLASH_SECURE_REASON_GATE_OPEN = 4,
	/** @brief The array is closed but some block below the boundary is not
	 * protected, so the protection has a hole in it.
	 */
	FLASH_SECURE_REASON_COVERAGE = 5,
	/** @brief The chip did not answer. */
	FLASH_SECURE_REASON_IO_ERROR = 6,
};

/** @brief What the last probe of the chip found. */
struct flash_secure_status {
	/** @brief Which part it is. */
	enum flash_secure_part part;
	/** @brief Its JEDEC ID, packed as 0x00MMTTCC. */
	uint32_t jedec_id;
	/** @brief Why @ref secure is false. */
	enum flash_secure_reason reason;
	/** @brief Protected blocks below @ref FLASH_LOCK_BOUNDARY. */
	uint16_t locked_below;
	/** @brief Protected blocks above @ref FLASH_LOCK_BOUNDARY that were
	 * sampled. The region above the boundary is meant to stay writable,
	 * so anything here is a fault.
	 */
	uint16_t locked_above;
	/** @brief A password has been set and the chip enforces it. */
	bool mode_enabled;
	/** @brief The protection can be changed without the password. */
	bool gate_open;
	/** @brief The array below the boundary cannot be written. */
	bool secure;
	/** @brief The running image has been confirmed to the bootloader. */
	bool img_confirmed;
	/** @brief This firmware will set protection on this part, not just
	 * read it.
	 */
	bool provisionable;
};

/**
 * @brief What the last probe found
 *
 * Cached; reading it costs nothing and talks to no hardware.
 */
const struct flash_secure_status *flash_secure_status(void);

/**
 * @brief Ask the chip again and update the cached status and telemetry
 */
int flash_secure_refresh(void);

/**
 * @brief Whether a host write to this span can be expected to take effect
 *
 * A span that starts below the boundary is refused while the array is
 * closed. Anything above the boundary, and anything at all on a chip that
 * was never provisioned, is allowed.
 */
bool flash_secure_write_allowed(uint32_t addr, uint32_t len);

/**
 * @brief Clear whatever volatile protection the chip powers up with
 *
 * A no-op on parts that have none.
 */
int flash_secure_prepare_writable(void);

/**
 * @brief Probe the chip during boot
 *
 * Records the result in telemetry and in the init failure bitmap, and
 * always returns 0: a chip that cannot be probed is a chip that is not
 * protected, which is not a reason to refuse to boot.
 */
int flash_secure_boot_probe(void);

#endif /* LIB_TENSTORRENT_BH_ARC_FLASH_SECURE_H_ */
