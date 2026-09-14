/*
 * Copyright (c) 2026 Tenstorrent AI ULC
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/* Carries one flash command from the protection code to the chip, through
 * the flash driver's raw transfer operation. The seam exists so that the
 * protection code can be tested against software models of the four parts
 * without a flash device.
 */

#include <errno.h>

#include <zephyr/devicetree.h>
#include <zephyr/drivers/flash.h>
#include <zephyr/drivers/flash/mspi_nor_flash_api_ex.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "flash_secure.h"
#include "flash_secure_xfer.h"

LOG_MODULE_DECLARE(flash_secure, CONFIG_TT_APP_LOG_LEVEL);

/* Reset Enable, then Reset Memory. */
#define CMD_RESET_ENABLE 0x66
#define CMD_RESET_MEMORY 0x99

/* Longest reset recovery among the four parts, rounded up. */
#define RESET_RECOVERY_US 100

/* Never emit these as a command. On GigaDevice and Winbond parts they are
 * the documented prefix that turns a status register write into a permanent,
 * irreversible one; a stray one of these would take the chip's configuration
 * out of reach for good.
 */
#define CMD_FORBIDDEN_A 0xAA
#define CMD_FORBIDDEN_B 0x55

static const struct device *flash = DEVICE_DT_GET_OR_NULL(DT_NODELABEL(spi_flash));

#if defined(CONFIG_TT_BH_ARC_FLASH_SECURE_TEST_HOOK)
static flash_secure_xfer_hook_t xfer_hook;

void flash_secure_set_xfer_hook(flash_secure_xfer_hook_t hook)
{
	xfer_hook = hook;
}
#endif

int flash_secure_xfer(const struct fsx *x)
{
	struct flash_mspi_nor_xfer in = {
		.cmd = x->cmd,
		.addr_length = x->addr_len,
		.addr = x->addr,
		.rx_dummy_cycles = x->rx_dummy,
		.tx_buf = x->tx,
		.tx_count = x->tx_len,
		.rx_buf = x->rx,
		.rx_count = x->rx_len,
		.wait_timeout_ms = x->wait_timeout_ms,
	};

	if (x->cmd == CMD_FORBIDDEN_A || x->cmd == CMD_FORBIDDEN_B) {
		LOG_ERR("Refusing to send 0x%02x", x->cmd);
		return -EPERM;
	}

#if defined(CONFIG_TT_BH_ARC_FLASH_SECURE_TEST_HOOK)
	if (xfer_hook != NULL) {
		return xfer_hook(x);
	}
#endif

	if (!device_is_ready(flash)) {
		return -ENODEV;
	}

	if (x->flags & FSX_WREN) {
		in.flags |= FLASH_MSPI_NOR_XFER_WREN;
	}
	if (x->flags & FSX_WAIT) {
		in.flags |= FLASH_MSPI_NOR_XFER_WAIT_WIP;
	}

	return flash_ex_op(flash, FLASH_EX_OP_MSPI_NOR_XFER, (uintptr_t)&in, NULL);
}

int flash_secure_soft_reset(void)
{
	int rc = flash_secure_xfer(&(struct fsx){.cmd = CMD_RESET_ENABLE});

	if (rc < 0) {
		return rc;
	}

	rc = flash_secure_xfer(&(struct fsx){.cmd = CMD_RESET_MEMORY});
	if (rc < 0) {
		return rc;
	}

	k_busy_wait(RESET_RECOVERY_US);

	/* A reset is what re-arms the volatile protection on the parts that
	 * have any, so the chip is not writable again until it is cleared.
	 */
	return flash_secure_prepare_writable();
}
