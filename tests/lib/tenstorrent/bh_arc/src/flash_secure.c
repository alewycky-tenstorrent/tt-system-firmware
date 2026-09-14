/*
 * Copyright (c) 2026 Tenstorrent AI ULC
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/* The flash protection code against software models of the chips.
 *
 * The models answer only the commands their datasheet defines, in the form it
 * defines them, and record anything else. A firmware that sends the wrong
 * opcode, forgets the four byte address on a protection command, or tries to
 * change protection with the gate shut therefore fails here rather than on a
 * part that cannot be put back.
 */

#include <string.h>

#include <zephyr/ztest.h>

#include <tenstorrent/msgqueue.h>
#include <tenstorrent/smc_msg.h>

#include "cloud_ready.h"
#include "flash_secure.h"
#include "flash_secure_xfer.h"
#include "init.h"
#include "telemetry.h"

/* Enough blocks to cover the boundary and the sampled region above it. */
#define MODEL_BLOCKS (FLASH_LOCK_BLOCKS_BELOW + 8)

#define MT25Q_JEDEC_ID 0x20BB20
#define MX25U_JEDEC_ID 0xC2253A
#define GD25_JEDEC_ID  0xC8631A
#define W25Q_JEDEC_ID  0xEF6020

/* Exit codes of the four messages, as the host sees them. */
#define SECURE_OK           0
#define SECURE_ERR_IO       1
#define SECURE_ERR_UNSUPPORTED 2
#define SECURE_ERR_PASSWORD 3
#define SECURE_ERR_REFUSED  4
#define SECURE_ERR_PROVISIONED 5
#define SECURE_ERR_MAGIC    6
#define SECURE_ERR_STATE    7

/* Bit positions of the packed state in data[2]. */
#define STATE_PART_MASK     0x0F
#define STATE_MODE_ENABLED  BIT(4)
#define STATE_GATE_OPEN     BIT(5)
#define STATE_SECURE        BIT(6)
#define STATE_IMG_CONFIRMED BIT(7)
#define STATE_REASON_SHIFT  8
#define STATE_REASON_MASK   0x0F
#define STATE_PROVISIONABLE BIT(12)

struct part_model {
	uint32_t jedec_id;
	bool mode_enabled;
	bool gate_open;
	bool wpsel;
	bool dpb_set;
	uint8_t password[8];
	bool locked[MODEL_BLOCKS];
	/* A block that accepts protection and discards it, as a block whose
	 * protection registers are worn out would. -1 for none.
	 */
	int refuse_block;

	/* What the firmware did, and anything it did that it should not. */
	uint16_t lock_set_count;
	uint16_t unlock_all_count;
	uint16_t reset_count;
	bool saw_unknown_cmd;
	uint8_t unknown_cmd;
	bool saw_lock_without_address;
	bool saw_lock_with_gate_shut;
	bool saw_password_write_after_mode;
	bool saw_reserved_bit_cleared;
};

static struct part_model model;

static void model_reset(uint32_t jedec_id)
{
	memset(&model, 0, sizeof(model));
	model.jedec_id = jedec_id;
	model.refuse_block = -1;
	/* A part out of the factory: no password set, nothing protected, and
	 * the protection commands available.
	 */
	model.gate_open = true;
	memset(model.password, 0xFF, sizeof(model.password));
}

static void model_unknown(uint8_t cmd)
{
	model.saw_unknown_cmd = true;
	model.unknown_cmd = cmd;
}

static int model_block_index(const struct fsx *x)
{
	if (x->addr_len != 4) {
		model.saw_lock_without_address = true;
		return -1;
	}

	uint32_t blk = x->addr / FLASH_LOCK_BLOCK_SIZE;

	return blk < MODEL_BLOCKS ? (int)blk : -1;
}

/* Commands every part answers the same way. */
static int model_common(const struct fsx *x, bool *handled)
{
	int blk;

	*handled = true;

	switch (x->cmd) {
	case 0x9F: /* Read Identification */
		if (x->rx_len != 3) {
			return -EINVAL;
		}
		x->rx[0] = model.jedec_id >> 16;
		x->rx[1] = model.jedec_id >> 8;
		x->rx[2] = model.jedec_id;
		return 0;

	case 0x04: /* Write Disable */
		return 0;

	case 0xE2: /* Read block protection */
		blk = model_block_index(x);
		if (blk < 0 || x->rx_len != 1) {
			return -EINVAL;
		}
		if (model.jedec_id == MT25Q_JEDEC_ID) {
			/* Micron reports bit 0 clear for a protected block. */
			x->rx[0] = model.locked[blk] ? 0xFE : 0xFF;
		} else {
			x->rx[0] = model.locked[blk] ? 0xFF : 0x00;
		}
		return 0;

	case 0xE3: /* Protect one block */
		blk = model_block_index(x);
		if (blk < 0) {
			return -EINVAL;
		}
		if (model.mode_enabled && !model.gate_open) {
			/* Accepted and discarded, which is exactly what makes
			 * read back the only check that works.
			 */
			model.saw_lock_with_gate_shut = true;
			return 0;
		}
		if (blk == model.refuse_block) {
			return 0;
		}
		model.locked[blk] = true;
		model.lock_set_count++;
		return 0;

	case 0xE4: /* Clear all block protection */
		if (model.mode_enabled && !model.gate_open) {
			model.saw_lock_with_gate_shut = true;
			return 0;
		}
		memset(model.locked, 0, sizeof(model.locked));
		model.unlock_all_count++;
		return 0;

	case 0x66: /* Reset Enable */
		return 0;

	case 0x99: /* Reset Memory */
		model.reset_count++;
		/* A reset shuts the gate and re-arms volatile protection. */
		if (model.mode_enabled) {
			model.gate_open = false;
		}
		if (model.wpsel) {
			model.dpb_set = true;
		}
		return 0;

	default:
		*handled = false;
		return 0;
	}
}

/* Password register access, with the address and dummy form each part uses. */
static int model_password(const struct fsx *x, uint8_t addr_len, uint8_t rx_dummy,
			  bool *handled)
{
	*handled = true;

	switch (x->cmd) {
	case 0x27: /* Read password */
		if (x->addr_len != addr_len || x->rx_dummy != rx_dummy ||
		    x->rx_len != sizeof(model.password)) {
			return -EINVAL;
		}
		memcpy(x->rx, model.password, sizeof(model.password));
		return 0;

	case 0x28: /* Write password */
		if (x->addr_len != addr_len || x->tx_len != sizeof(model.password)) {
			return -EINVAL;
		}
		if (model.mode_enabled) {
			/* Once password mode is on the register is read only. */
			model.saw_password_write_after_mode = true;
			return 0;
		}
		memcpy(model.password, x->tx, sizeof(model.password));
		return 0;

	case 0x29: /* Present password */
		if (x->addr_len != addr_len || x->tx_len != sizeof(model.password)) {
			return -EINVAL;
		}
		if (memcmp(x->tx, model.password, sizeof(model.password)) == 0) {
			model.gate_open = true;
		} else {
			model.gate_open = false;
		}
		return 0;

	default:
		*handled = false;
		return 0;
	}
}

static int model_mt25q(const struct fsx *x)
{
	bool handled;
	int rc = model_common(x, &handled);

	if (handled) {
		return rc;
	}

	rc = model_password(x, 0, 0, &handled);
	if (handled) {
		return rc;
	}

	switch (x->cmd) {
	case 0xA7: /* Read Global Freeze Bit */
		if (x->rx_len != 1) {
			return -EINVAL;
		}
		x->rx[0] = model.gate_open ? 0x00 : 0x01;
		return 0;

	case 0xA6: /* Write Global Freeze Bit */
		model.gate_open = false;
		return 0;

	case 0x2D: /* Read Sector Protection Register */
		if (x->rx_len != 2) {
			return -EINVAL;
		}
		x->rx[0] = model.mode_enabled ? 0xFB : 0xFF;
		x->rx[1] = 0xFF;
		return 0;

	case 0x2C: /* Write Sector Protection Register, one time */
		if (x->tx_len != 2) {
			return -EINVAL;
		}
		/* The part takes the low byte first. A firmware that sends
		 * them the other way round would clear a reserved bit of the
		 * high byte instead of the password mode bit of the low one.
		 */
		if (x->tx[1] != 0xFF) {
			model.saw_reserved_bit_cleared = true;
			return 0;
		}
		if ((x->tx[0] & BIT(1)) == 0) {
			/* Would foreclose password mode for good. */
			model.saw_reserved_bit_cleared = true;
			return 0;
		}
		if ((x->tx[0] & BIT(2)) == 0) {
			model.mode_enabled = true;
		}
		return 0;

	case 0x70: /* Read flag status */
		if (x->rx_len != 1) {
			return -EINVAL;
		}
		x->rx[0] = 0x80;
		return 0;

	case 0x50: /* Clear flag status */
		return 0;

	default:
		model_unknown(x->cmd);
		return -EIO;
	}
}

static int model_mx25u(const struct fsx *x)
{
	bool handled;
	int rc = model_common(x, &handled);

	if (handled) {
		return rc;
	}

	rc = model_password(x, 4, 8, &handled);
	if (handled) {
		return rc;
	}

	switch (x->cmd) {
	case 0x2D: /* Read Lock Register */
		if (x->rx_len != 2) {
			return -EINVAL;
		}
		x->rx[0] = (model.mode_enabled ? 0xFB : 0xFF) &
			   (model.gate_open ? 0xFF : (uint8_t)~BIT(6));
		x->rx[1] = 0xFF;
		return 0;

	case 0x2C: /* Write Lock Register */
		if (x->tx_len != 2) {
			return -EINVAL;
		}
		if ((x->tx[0] & BIT(2)) == 0) {
			model.mode_enabled = true;
		}
		return 0;

	case 0x2B: /* Read security register */
		if (x->rx_len != 1) {
			return -EINVAL;
		}
		x->rx[0] = model.wpsel ? BIT(7) : 0;
		return 0;

	case 0x68: /* WPSEL, one time */
		model.wpsel = true;
		model.dpb_set = true;
		return 0;

	case 0x98: /* Gang block unlock */
		model.dpb_set = false;
		return 0;

	default:
		model_unknown(x->cmd);
		return -EIO;
	}
}

static int model_gd25(const struct fsx *x)
{
	bool handled;
	int rc = model_common(x, &handled);

	if (handled) {
		return rc;
	}

	rc = model_password(x, 0, 0, &handled);
	if (handled) {
		return rc;
	}

	switch (x->cmd) {
	case 0x15: /* Read status register 3 */
		if (x->rx_len != 1) {
			return -EINVAL;
		}
		x->rx[0] = model.mode_enabled ? BIT(2) : 0;
		return 0;

	case 0x11: /* Write status register 3 */
		if (x->tx_len != 1) {
			return -EINVAL;
		}
		if (x->tx[0] & BIT(2)) {
			model.mode_enabled = true;
		}
		return 0;

	case 0x70: /* Read flag status */
		if (x->rx_len != 1) {
			return -EINVAL;
		}
		x->rx[0] = model.gate_open ? BIT(2) : 0;
		return 0;

	case 0x30: /* Clear flag status */
		return 0;

	default:
		model_unknown(x->cmd);
		return -EIO;
	}
}

static int model_w25q(const struct fsx *x)
{
	bool handled;
	int rc = model_common(x, &handled);

	if (handled) {
		return rc;
	}

	rc = model_password(x, 4, 8, &handled);
	if (handled) {
		return rc;
	}

	switch (x->cmd) {
	case 0x45: /* Read lock register */
		if (x->rx_len != 1) {
			return -EINVAL;
		}
		/* Bit 2 set means password mode is still off; bit 6 is the
		 * gate. An unprovisioned part reads 44h.
		 */
		x->rx[0] = (model.mode_enabled ? 0 : BIT(2)) |
			   (model.gate_open ? BIT(6) : 0);
		return 0;

	case 0x2C: /* Write lock register */
		if (x->tx_len != 2 || x->tx[0] != x->tx[1]) {
			return -EINVAL;
		}
		if ((x->tx[0] & BIT(2)) == 0) {
			model.mode_enabled = true;
		}
		return 0;

	default:
		model_unknown(x->cmd);
		return -EIO;
	}
}

static int model_xfer(const struct fsx *x)
{
	switch (model.jedec_id) {
	case MT25Q_JEDEC_ID:
		return model_mt25q(x);
	case MX25U_JEDEC_ID:
		return model_mx25u(x);
	case GD25_JEDEC_ID:
		return model_gd25(x);
	case W25Q_JEDEC_ID:
		return model_w25q(x);
	default: {
		bool handled;
		int rc = model_common(x, &handled);

		if (!handled) {
			model_unknown(x->cmd);
			return -EIO;
		}
		return rc;
	}
	}
}

static int no_flash(const struct fsx *x)
{
	ARG_UNUSED(x);

	return -ENODEV;
}

/* ------------------------------------------------------------- helpers ---- */

static union request req;
static struct response rsp;

static uint32_t send_secure(uint8_t code, const uint8_t *pw, uint32_t confirm)
{
	memset(&req, 0, sizeof(req));
	memset(&rsp, 0, sizeof(rsp));
	req.command_code = code;

	if (code == TT_SMC_MSG_FLASH_SECURE_PROVISION) {
		memcpy(req.flash_secure_provision.password, pw, 8);
		req.flash_secure_provision.confirm = confirm;
	} else if (pw != NULL) {
		memcpy(req.flash_secure_password.password, pw, 8);
	}

	msgqueue_request_push(0, &req);
	process_message_queues();
	msgqueue_response_pop(0, &rsp);

	return rsp.data[0];
}

static const uint8_t good_pw[8] = {1, 2, 3, 4, 5, 6, 7, 8};
static const uint8_t bad_pw[8] = {9, 9, 9, 9, 9, 9, 9, 9};

/* Put the model in the state a provisioned part is in: a password set, every
 * block below the boundary protected, and the gate shut. Done to the model
 * directly, because the firmware will not provision a part whose constants
 * are unconfirmed.
 */
static void model_provisioned(uint32_t jedec_id)
{
	model_reset(jedec_id);
	memcpy(model.password, good_pw, sizeof(good_pw));
	model.mode_enabled = true;
	model.gate_open = false;
	for (int i = 0; i < FLASH_LOCK_BLOCKS_BELOW; i++) {
		model.locked[i] = true;
	}
}

static void assert_model_clean(void)
{
	zassert_false(model.saw_unknown_cmd, "Sent 0x%02x, which this part does not define",
		      model.unknown_cmd);
	zassert_false(model.saw_lock_without_address,
		      "Sent a protection command without a four byte address");
	zassert_false(model.saw_reserved_bit_cleared,
		      "Wrote a one time register in a form that clears a bit it should not");
}

/* ---------------------------------------------------------------- tests --- */

ZTEST(flash_secure, test_status_no_flash)
{
	flash_secure_set_xfer_hook(no_flash);

	zassert_equal(send_secure(TT_SMC_MSG_FLASH_SECURE_STATUS, NULL, 0), SECURE_OK,
		      "Status reports, it does not fail");
	zassert_equal((rsp.data[2] >> STATE_REASON_SHIFT) & STATE_REASON_MASK,
		      FLASH_SECURE_REASON_IO_ERROR, "A chip that does not answer says so");
	zassert_false(rsp.data[2] & STATE_SECURE, "Nothing is protected");
}

ZTEST(flash_secure, test_status_unknown_part)
{
	flash_secure_set_xfer_hook(model_xfer);
	model_reset(0x123456);

	zassert_equal(send_secure(TT_SMC_MSG_FLASH_SECURE_STATUS, NULL, 0), SECURE_OK);
	zassert_equal(rsp.data[1], 0x123456, "The ID is reported whether or not we know it");
	zassert_equal((rsp.data[2] >> STATE_REASON_SHIFT) & STATE_REASON_MASK,
		      FLASH_SECURE_REASON_UNSUPPORTED_PART);
	zassert_equal(rsp.data[2] & STATE_PART_MASK, FLASH_SECURE_PART_UNKNOWN);
}

ZTEST(flash_secure, test_status_each_part_unprovisioned)
{
	const struct {
		uint32_t jedec_id;
		enum flash_secure_part part;
	} parts[] = {
		{MT25Q_JEDEC_ID, FLASH_SECURE_PART_MT25Q},
		{MX25U_JEDEC_ID, FLASH_SECURE_PART_MX25U},
		{GD25_JEDEC_ID, FLASH_SECURE_PART_GD25},
		{W25Q_JEDEC_ID, FLASH_SECURE_PART_W25Q},
	};

	flash_secure_set_xfer_hook(model_xfer);

	for (int i = 0; i < ARRAY_SIZE(parts); i++) {
		model_reset(parts[i].jedec_id);

		zassert_equal(send_secure(TT_SMC_MSG_FLASH_SECURE_STATUS, NULL, 0), SECURE_OK);
		zassert_equal(rsp.data[1], parts[i].jedec_id, "part %d", i);
		zassert_equal(rsp.data[2] & STATE_PART_MASK, parts[i].part, "part %d", i);
		zassert_equal((rsp.data[2] >> STATE_REASON_SHIFT) & STATE_REASON_MASK,
			      FLASH_SECURE_REASON_NOT_PROVISIONED, "part %d", i);
		zassert_false(rsp.data[2] & STATE_SECURE, "part %d", i);
		assert_model_clean();
	}
}

ZTEST(flash_secure, test_status_provisioned_is_secure)
{
	flash_secure_set_xfer_hook(model_xfer);
	model_provisioned(MT25Q_JEDEC_ID);

	zassert_equal(send_secure(TT_SMC_MSG_FLASH_SECURE_STATUS, NULL, 0), SECURE_OK);
	zassert_true(rsp.data[2] & STATE_MODE_ENABLED, "A password is set");
	zassert_false(rsp.data[2] & STATE_GATE_OPEN, "The gate is shut");
	zassert_true(rsp.data[2] & STATE_SECURE, "So the array is protected");
	zassert_equal((rsp.data[2] >> STATE_REASON_SHIFT) & STATE_REASON_MASK,
		      FLASH_SECURE_REASON_NONE);
	zassert_equal(rsp.data[3] & 0xFFFF, FLASH_LOCK_BLOCKS_BELOW,
		      "Every block below the boundary is protected");
	zassert_equal(rsp.data[3] >> 16, 0, "And none above it");
	assert_model_clean();
}

ZTEST(flash_secure, test_status_reports_a_hole)
{
	flash_secure_set_xfer_hook(model_xfer);
	model_provisioned(MT25Q_JEDEC_ID);
	model.locked[FLASH_LOCK_BLOCKS_BELOW / 2] = false;

	zassert_equal(send_secure(TT_SMC_MSG_FLASH_SECURE_STATUS, NULL, 0), SECURE_OK);
	zassert_false(rsp.data[2] & STATE_SECURE, "A gap is not protection");
	zassert_equal((rsp.data[2] >> STATE_REASON_SHIFT) & STATE_REASON_MASK,
		      FLASH_SECURE_REASON_COVERAGE);
	zassert_equal(rsp.data[3] & 0xFFFF, FLASH_LOCK_BLOCKS_BELOW - 1);
}

ZTEST(flash_secure, test_open_needs_the_password)
{
	flash_secure_set_xfer_hook(model_xfer);
	model_provisioned(MT25Q_JEDEC_ID);

	zassert_equal(send_secure(TT_SMC_MSG_FLASH_SECURE_OPEN, bad_pw, 0),
		      SECURE_ERR_PASSWORD, "A wrong password is refused");
	zassert_false(model.gate_open, "And leaves the gate shut");
	zassert_equal(model.unlock_all_count, 0, "And unlocks nothing");
	assert_model_clean();
}

ZTEST(flash_secure, test_open_then_close)
{
	flash_secure_set_xfer_hook(model_xfer);
	model_provisioned(MT25Q_JEDEC_ID);

	zassert_equal(send_secure(TT_SMC_MSG_FLASH_SECURE_OPEN, good_pw, 0), SECURE_OK);
	zassert_true(model.gate_open, "The password opened the gate");
	zassert_equal(model.unlock_all_count, 1, "And the protection was cleared once");
	for (int i = 0; i < FLASH_LOCK_BLOCKS_BELOW; i++) {
		zassert_false(model.locked[i], "block %d should be writable", i);
	}
	zassert_false(flash_secure_status()->secure, "An open array is not protected");

	zassert_equal(send_secure(TT_SMC_MSG_FLASH_SECURE_CLOSE, good_pw, 0), SECURE_OK);
	zassert_false(model.gate_open, "Closing shuts the gate");
	zassert_equal(model.lock_set_count, FLASH_LOCK_BLOCKS_BELOW,
		      "And protects every block below the boundary");
	for (int i = FLASH_LOCK_BLOCKS_BELOW; i < MODEL_BLOCKS; i++) {
		zassert_false(model.locked[i], "block %d above the boundary must stay writable",
			      i);
	}
	zassert_true(flash_secure_status()->secure);
	assert_model_clean();
}

ZTEST(flash_secure, test_close_refuses_a_block_that_will_not_take)
{
	flash_secure_set_xfer_hook(model_xfer);
	model_provisioned(MT25Q_JEDEC_ID);
	zassert_equal(send_secure(TT_SMC_MSG_FLASH_SECURE_OPEN, good_pw, 0), SECURE_OK);

	model.refuse_block = FLASH_LOCK_BLOCKS_BELOW / 2;

	zassert_equal(send_secure(TT_SMC_MSG_FLASH_SECURE_CLOSE, good_pw, 0),
		      SECURE_ERR_REFUSED, "A block that will not protect stops the close");
	zassert_true(model.gate_open,
		     "And the gate is left open, so the device can still be recovered");
}

ZTEST(flash_secure, test_open_and_close_need_a_provisioned_part)
{
	flash_secure_set_xfer_hook(model_xfer);
	model_reset(MT25Q_JEDEC_ID);

	zassert_equal(send_secure(TT_SMC_MSG_FLASH_SECURE_OPEN, good_pw, 0), SECURE_ERR_STATE);
	zassert_equal(send_secure(TT_SMC_MSG_FLASH_SECURE_CLOSE, good_pw, 0), SECURE_ERR_STATE);
	assert_model_clean();
}

ZTEST(flash_secure, test_provision_needs_the_magic)
{
	flash_secure_set_xfer_hook(model_xfer);
	model_reset(MT25Q_JEDEC_ID);

	zassert_equal(send_secure(TT_SMC_MSG_FLASH_SECURE_PROVISION, good_pw, 0),
		      SECURE_ERR_MAGIC, "Setting a password is one way, so it is spelled out");
	zassert_false(model.mode_enabled);
}

ZTEST(flash_secure, test_provision_is_refused_while_unconfirmed)
{
	flash_secure_set_xfer_hook(model_xfer);

	/* No part is provisionable in a default build: every one of them has
	 * something in its one-way path that silicon has not answered yet.
	 */
	const uint32_t ids[] = {MT25Q_JEDEC_ID, MX25U_JEDEC_ID, GD25_JEDEC_ID, W25Q_JEDEC_ID};

	for (int i = 0; i < ARRAY_SIZE(ids); i++) {
		model_reset(ids[i]);

		if (flash_secure_status()->provisionable) {
			continue;
		}

		zassert_equal(send_secure(TT_SMC_MSG_FLASH_SECURE_PROVISION, good_pw,
					  FLASH_SECURE_PROVISION_MAGIC),
			      SECURE_ERR_REFUSED, "part %d", i);
		zassert_false(model.mode_enabled, "part %d must not be in password mode", i);
		zassert_equal(model.lock_set_count, 0, "part %d must not be protected", i);
	}
}

ZTEST(flash_secure, test_provision_sets_password_then_protection)
{
	flash_secure_set_xfer_hook(model_xfer);
	model_reset(MT25Q_JEDEC_ID);
	zassert_equal(flash_secure_refresh(), 0);

	if (!flash_secure_status()->provisionable) {
		ztest_test_skip();
	}

	zassert_equal(send_secure(TT_SMC_MSG_FLASH_SECURE_PROVISION, good_pw,
				  FLASH_SECURE_PROVISION_MAGIC),
		      SECURE_OK);

	zassert_mem_equal(model.password, good_pw, sizeof(good_pw),
			  "The password should have been written");
	zassert_true(model.mode_enabled, "And password mode enabled after it");
	zassert_false(model.gate_open, "And the gate shut at the end");
	zassert_equal(model.lock_set_count, FLASH_LOCK_BLOCKS_BELOW,
		      "And every block below the boundary protected");
	for (int i = FLASH_LOCK_BLOCKS_BELOW; i < MODEL_BLOCKS; i++) {
		zassert_false(model.locked[i], "block %d above the boundary must stay writable",
			      i);
	}
	assert_model_clean();

	/* And it is not a thing that can be done twice. */
	zassert_equal(send_secure(TT_SMC_MSG_FLASH_SECURE_PROVISION, good_pw,
				  FLASH_SECURE_PROVISION_MAGIC),
		      SECURE_ERR_PROVISIONED);
}

ZTEST(flash_secure, test_provision_refuses_a_guessable_password)
{
	static const uint8_t all_ones[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
	static const uint8_t all_zeros[8] = {0};

	flash_secure_set_xfer_hook(model_xfer);
	model_reset(MT25Q_JEDEC_ID);
	zassert_equal(flash_secure_refresh(), 0);

	if (!flash_secure_status()->provisionable) {
		ztest_test_skip();
	}

	zassert_equal(send_secure(TT_SMC_MSG_FLASH_SECURE_PROVISION, all_ones,
				  FLASH_SECURE_PROVISION_MAGIC),
		      SECURE_ERR_PASSWORD, "All ones is what an unprovisioned part holds");
	zassert_equal(send_secure(TT_SMC_MSG_FLASH_SECURE_PROVISION, all_zeros,
				  FLASH_SECURE_PROVISION_MAGIC),
		      SECURE_ERR_PASSWORD, "All zeros is a field nobody filled in");
	zassert_false(model.mode_enabled);
	zassert_equal(model.lock_set_count, 0);
}

ZTEST(flash_secure, test_write_allowed_follows_the_boundary)
{
	flash_secure_set_xfer_hook(model_xfer);

	model_reset(MT25Q_JEDEC_ID);
	zassert_equal(flash_secure_refresh(), 0);
	zassert_true(flash_secure_write_allowed(0, 4),
		     "An unprovisioned part refuses nothing");

	model_provisioned(MT25Q_JEDEC_ID);
	zassert_equal(flash_secure_refresh(), 0);
	zassert_true(flash_secure_status()->secure);

	zassert_false(flash_secure_write_allowed(0, 4), "The start of the array is protected");
	zassert_false(flash_secure_write_allowed(FLASH_LOCK_BOUNDARY - 1, 1),
		      "The last byte below the boundary is protected");
	zassert_true(flash_secure_write_allowed(FLASH_LOCK_BOUNDARY, 1),
		     "The boundary itself is writable");
	zassert_true(flash_secure_write_allowed(FLASH_LOCK_BOUNDARY + 0x10000, 0x1000),
		     "And so is everything above it");
}

ZTEST(flash_secure, test_the_gate_shuts_on_reset)
{
	flash_secure_set_xfer_hook(model_xfer);

	/* Macronix and Winbond have no command that shuts the gate, so the
	 * close is a reset. The model only shuts the gate on 99h, so a close
	 * that does not reset leaves it open and fails here.
	 */
	model_provisioned(W25Q_JEDEC_ID);
	zassert_equal(send_secure(TT_SMC_MSG_FLASH_SECURE_OPEN, good_pw, 0), SECURE_OK);
	zassert_true(model.gate_open);

	zassert_equal(send_secure(TT_SMC_MSG_FLASH_SECURE_CLOSE, good_pw, 0), SECURE_OK);
	zassert_true(model.reset_count > 0, "The close has to reset the part");
	zassert_false(model.gate_open);
	assert_model_clean();
}

ZTEST(flash_secure, test_macronix_clears_volatile_protection)
{
	flash_secure_set_xfer_hook(model_xfer);
	model_provisioned(MX25U_JEDEC_ID);
	model.wpsel = true;
	model.dpb_set = true;

	zassert_equal(send_secure(TT_SMC_MSG_FLASH_SECURE_OPEN, good_pw, 0), SECURE_OK);
	zassert_false(model.dpb_set,
		      "Every block powers up protected on this part until it is cleared");
	assert_model_clean();
}

ZTEST(flash_secure, test_unknown_part_is_not_touched)
{
	flash_secure_set_xfer_hook(model_xfer);
	model_reset(0x123456);

	zassert_equal(send_secure(TT_SMC_MSG_FLASH_SECURE_OPEN, good_pw, 0),
		      SECURE_ERR_UNSUPPORTED);
	zassert_equal(send_secure(TT_SMC_MSG_FLASH_SECURE_PROVISION, good_pw,
				  FLASH_SECURE_PROVISION_MAGIC),
		      SECURE_ERR_UNSUPPORTED);
	zassert_equal(model.lock_set_count, 0);
	zassert_false(model.mode_enabled);
}

/* The one bit a cloud host reads before starting a client on this chip. */
static bool reported_cloud_ready(void)
{
	return GetTelemetryTag(TAG_CLOUD_READY) != 0;
}

static bool reported_flash_secure(void)
{
	return GetTelemetryTag(TAG_FLASH_SECURE) != 0;
}

ZTEST(flash_secure, test_the_ready_bit_needs_the_flash_protected)
{
	flash_secure_set_xfer_hook(model_xfer);

	model_reset(MT25Q_JEDEC_ID);
	zassert_equal(flash_secure_refresh(), 0);
	zassert_false(reported_flash_secure(), "An unprovisioned part is not protected");
	zassert_false(reported_cloud_ready(),
		      "And a chip whose firmware anyone can rewrite is not ready");

	model_provisioned(MT25Q_JEDEC_ID);
	zassert_equal(flash_secure_refresh(), 0);
	zassert_true(reported_flash_secure(), "A closed array is protected");
	zassert_true(reported_cloud_ready(), "And that chip is ready");
}

ZTEST(flash_secure, test_the_ready_bit_follows_the_array)
{
	flash_secure_set_xfer_hook(model_xfer);
	model_provisioned(MT25Q_JEDEC_ID);

	zassert_equal(send_secure(TT_SMC_MSG_FLASH_SECURE_STATUS, NULL, 0), SECURE_OK);
	zassert_equal(rsp.data[4], 1, "The status reply carries the same bit");
	zassert_true(reported_cloud_ready());

	/* Opening the array to update the firmware makes the chip unfit to
	 * hand to anyone until it is closed again.
	 */
	zassert_equal(send_secure(TT_SMC_MSG_FLASH_SECURE_OPEN, good_pw, 0), SECURE_OK);
	zassert_false(reported_cloud_ready(), "An open array is not ready");
	zassert_false(reported_flash_secure());

	zassert_equal(send_secure(TT_SMC_MSG_FLASH_SECURE_STATUS, NULL, 0), SECURE_OK);
	zassert_equal(rsp.data[4], 0, "And the status reply says so too");

	zassert_equal(send_secure(TT_SMC_MSG_FLASH_SECURE_CLOSE, good_pw, 0), SECURE_OK);
	zassert_true(reported_cloud_ready(), "Closing it again makes it ready");
}

ZTEST(flash_secure, test_the_ready_bit_is_zero_when_the_chip_is_silent)
{
	/* Nothing to read means nothing to assert, and the safe reading of
	 * "I cannot tell" is not ready.
	 */
	flash_secure_set_xfer_hook(no_flash);

	zassert_not_equal(flash_secure_refresh(), 0);
	zassert_false(reported_flash_secure());
	zassert_false(reported_cloud_ready());
}

ZTEST(flash_secure, test_a_hole_in_the_protection_is_not_ready)
{
	flash_secure_set_xfer_hook(model_xfer);
	model_provisioned(MT25Q_JEDEC_ID);
	model.locked[FLASH_LOCK_BLOCKS_BELOW / 2] = false;

	zassert_equal(flash_secure_refresh(), 0);
	zassert_false(reported_flash_secure(), "Protection with a gap is not protection");
	zassert_false(reported_cloud_ready());
}

ZTEST(flash_secure, test_a_locked_writable_region_is_not_ready)
{
	/* The firmware has to keep writing above the boundary while the chip
	 * is rented. A block protected up there is a chip that will stop
	 * being able to do its job, so it is not one to hand over.
	 */
	flash_secure_set_xfer_hook(model_xfer);
	model_provisioned(MT25Q_JEDEC_ID);
	model.locked[FLASH_LOCK_BLOCKS_BELOW] = true;

	zassert_equal(flash_secure_refresh(), 0);
	zassert_true(reported_flash_secure(), "The firmware region is still protected");
	zassert_false(reported_cloud_ready(), "But the chip is not ready");
}

ZTEST(flash_secure, test_a_failed_init_stage_is_not_ready)
{
	/* Readiness is more than the flash. A chip that did not come up
	 * correctly is not one to hand to a paying client either, and the
	 * firmware already calls a non-zero error_status0 a failed init.
	 */
	uint32_t saved = error_status0;

	flash_secure_set_xfer_hook(model_xfer);
	model_provisioned(MT25Q_JEDEC_ID);
	zassert_equal(flash_secure_refresh(), 0);
	zassert_true(reported_cloud_ready(), "precondition: this chip is ready");

	error_status0 = BIT(INIT_STAGE_GDDR_TRAIN);
	cloud_ready_update();
	zassert_false(reported_cloud_ready(), "A chip that failed GDDR training is not ready");
	zassert_true(reported_flash_secure(),
		     "But its flash is still protected: the two tags answer "
		     "different questions");

	error_status0 = saved;
	cloud_ready_update();
	zassert_true(reported_cloud_ready(), "And it is ready again once the failure clears");
}

static void flash_secure_after(void *fixture)
{
	ARG_UNUSED(fixture);

	flash_secure_set_xfer_hook(NULL);
}

ZTEST_SUITE(flash_secure, NULL, NULL, NULL, flash_secure_after, NULL);
