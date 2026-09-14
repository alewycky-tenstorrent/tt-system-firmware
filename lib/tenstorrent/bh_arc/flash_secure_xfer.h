/*
 * Copyright (c) 2026 Tenstorrent AI ULC
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef LIB_TENSTORRENT_BH_ARC_FLASH_SECURE_XFER_H_
#define LIB_TENSTORRENT_BH_ARC_FLASH_SECURE_XFER_H_

#include <stdint.h>

/** @brief Send Write Enable before the command. */
#define FSX_WREN BIT(0)
/** @brief Poll the status register until the part reports itself idle. */
#define FSX_WAIT BIT(1)

/**
 * @brief One command sent to the flash chip.
 *
 * A command carries either transmitted or received data, never both.
 */
struct fsx {
	/** @brief Command byte. */
	uint8_t cmd;
	/** @brief Number of address bytes, 0 or 4. */
	uint8_t addr_len;
	/** @brief Combination of @ref FSX_WREN and @ref FSX_WAIT. */
	uint8_t flags;
	/** @brief Cycles between address and received data, a multiple of 8. */
	uint8_t rx_dummy;
	/** @brief Address, used when @ref addr_len is not 0. */
	uint32_t addr;
	/** @brief Data to send. */
	const uint8_t *tx;
	/** @brief Where to put data received. */
	uint8_t *rx;
	/** @brief Number of bytes to send. */
	uint16_t tx_len;
	/** @brief Number of bytes to receive. */
	uint16_t rx_len;
	/** @brief Timeout of the @ref FSX_WAIT poll, 0 for the driver default. */
	uint32_t wait_timeout_ms;
};

/**
 * @brief Send one command to the flash chip
 *
 * @retval 0 on success
 * @retval -ENODEV if there is no flash device
 * @retval -EPERM if the command is on the refusal list
 * @retval negative errno from the flash driver otherwise
 */
int flash_secure_xfer(const struct fsx *x);

/**
 * @brief Reset the chip and put it back in a state where it accepts writes
 *
 * Sends Reset Enable and Reset Memory, waits out the reset, and then runs
 * the part's prepare_writable step, because a reset is what re-arms the
 * volatile protection on the parts that have any.
 */
int flash_secure_soft_reset(void);

#if defined(CONFIG_TT_BH_ARC_FLASH_SECURE_TEST_HOOK)
/** @brief Signature of a stand-in for the flash chip. */
typedef int (*flash_secure_xfer_hook_t)(const struct fsx *x);

/**
 * @brief Send commands to @p hook instead of to the flash chip
 *
 * For tests only. Passing NULL restores the real transport.
 */
void flash_secure_set_xfer_hook(flash_secure_xfer_hook_t hook);
#endif

#endif /* LIB_TENSTORRENT_BH_ARC_FLASH_SECURE_XFER_H_ */
