/*
 * Copyright (c) 2026 Tenstorrent AI ULC
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/* The only file that names a flash opcode, bit position or timing.
 *
 * Each part is one datasheet transcribed. Where a datasheet was ambiguous the
 * question was put to silicon on a Galaxy with all four parts fitted; see
 * scripts/flash_secure_bench/results/measured-constants.md. A part whose
 * answers are not all in yet is marked not provisionable: its protection is
 * still read and reported, but this firmware will not set it, because every
 * step that sets it is one-way.
 */

#include <errno.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>

#include "flash_secure_parts.h"
#include "flash_secure_xfer.h"

/* Region protection. Every part uses these three opcodes with a four byte
 * address, and reports FFh for a protected block, except Micron which
 * reports bit 0 clear.
 */
#define CMD_LOCK_SET       0xE3
#define CMD_LOCK_CLEAR_ALL 0xE4
#define CMD_LOCK_READ      0xE2

/* Password register. */
#define CMD_PASSWORD_READ  0x27
#define CMD_PASSWORD_WRITE 0x28
#define CMD_PASSWORD_UNLOCK 0x29

/* Write Disable. Write Enable is the transport's job; this is the undo. */
#define CMD_WRDI 0x04

/* Read Identification. */
#define CMD_RDID 0x9F

#define PASSWORD_LEN 8

/* How long the part is given to answer. Clearing every block is the slow one;
 * the rest are register writes.
 */
#define LOCK_SET_TIMEOUT_MS   100
#define UNLOCK_ALL_TIMEOUT_MS 2000

/* Settling time after presenting a password, before the gate is read back.
 * The datasheets quote single digit microseconds; this is not a hot path.
 */
#define PASSWORD_SETTLE_US 1000

static bool password_is_factory_default(const uint8_t pw[PASSWORD_LEN])
{
	for (int i = 0; i < PASSWORD_LEN; i++) {
		if (pw[i] != 0xFF) {
			return false;
		}
	}

	return true;
}

/* ------------------------------------------------------------ generic ops -- */

static int generic_read_lock_raw(uint32_t addr, uint8_t *raw)
{
	struct fsx x = {
		.cmd = CMD_LOCK_READ,
		.addr = addr,
		.addr_len = 4,
		.rx = raw,
		.rx_len = 1,
	};

	return flash_secure_xfer(&x);
}

/* FFh means protected on every part but Micron. */
static int generic_read_lock(uint32_t addr, bool *locked)
{
	uint8_t raw;
	int rc = generic_read_lock_raw(addr, &raw);

	if (rc == 0) {
		*locked = (raw == 0xFF);
	}

	return rc;
}

static int generic_lock_block(uint32_t addr)
{
	struct fsx x = {
		.cmd = CMD_LOCK_SET,
		.addr = addr,
		.addr_len = 4,
		.flags = FSX_WREN | FSX_WAIT,
		.wait_timeout_ms = LOCK_SET_TIMEOUT_MS,
	};

	return flash_secure_xfer(&x);
}

static int generic_unlock_all(void)
{
	struct fsx x = {
		.cmd = CMD_LOCK_CLEAR_ALL,
		.flags = FSX_WREN | FSX_WAIT,
		.wait_timeout_ms = UNLOCK_ALL_TIMEOUT_MS,
	};

	return flash_secure_xfer(&x);
}

static int generic_read_password(uint8_t pw[PASSWORD_LEN], uint8_t addr_len,
				 uint8_t rx_dummy)
{
	struct fsx x = {
		.cmd = CMD_PASSWORD_READ,
		.addr_len = addr_len,
		.rx_dummy = rx_dummy,
		.rx = pw,
		.rx_len = PASSWORD_LEN,
	};

	return flash_secure_xfer(&x);
}

static int generic_write_password(const uint8_t pw[PASSWORD_LEN], uint8_t addr_len)
{
	struct fsx x = {
		.cmd = CMD_PASSWORD_WRITE,
		.addr_len = addr_len,
		.flags = FSX_WREN | FSX_WAIT,
		.tx = pw,
		.tx_len = PASSWORD_LEN,
	};

	return flash_secure_xfer(&x);
}

static int generic_present_password(const uint8_t pw[PASSWORD_LEN], uint8_t addr_len,
				    bool needs_wren)
{
	struct fsx x = {
		.cmd = CMD_PASSWORD_UNLOCK,
		.addr_len = addr_len,
		.flags = needs_wren ? FSX_WREN : 0,
		.tx = pw,
		.tx_len = PASSWORD_LEN,
	};
	int rc = flash_secure_xfer(&x);

	if (rc == 0) {
		k_busy_wait(PASSWORD_SETTLE_US);
	}

	return rc;
}

/* Read a one or two byte register. */
static int read_reg(uint8_t cmd, uint8_t *buf, uint16_t len)
{
	struct fsx x = {
		.cmd = cmd,
		.rx = buf,
		.rx_len = len,
	};

	return flash_secure_xfer(&x);
}

static int write_reg(uint8_t cmd, const uint8_t *buf, uint16_t len)
{
	struct fsx x = {
		.cmd = cmd,
		.flags = FSX_WREN | FSX_WAIT,
		.tx = buf,
		.tx_len = len,
		.wait_timeout_ms = LOCK_SET_TIMEOUT_MS,
	};

	return flash_secure_xfer(&x);
}

static int send_cmd(uint8_t cmd, uint8_t flags)
{
	struct fsx x = {
		.cmd = cmd,
		.flags = flags,
		.wait_timeout_ms = LOCK_SET_TIMEOUT_MS,
	};

	return flash_secure_xfer(&x);
}

static bool supported_always(void)
{
	return true;
}

int flash_secure_read_jedec_id(uint32_t *jedec_id)
{
	uint8_t id[3];
	struct fsx x = {
		.cmd = CMD_RDID,
		.rx = id,
		.rx_len = sizeof(id),
	};
	int rc = flash_secure_xfer(&x);

	if (rc == 0) {
		*jedec_id = ((uint32_t)id[0] << 16) | ((uint32_t)id[1] << 8) | id[2];
	}

	return rc;
}

/* ----------------------------------------------- Micron MT25QU512ABB ------ */

/* The gate is the volatile Global Freeze Bit. The Sector Protection Register
 * holds the one-way password mode bit; its bit 1 must stay set, because
 * clearing it forecloses password mode for the life of the part.
 */
#define MT25Q_JEDEC_ID       0x20BB20
#define MT25Q_CMD_READ_GFB   0xA7
#define MT25Q_CMD_WRITE_GFB  0xA6
#define MT25Q_CMD_READ_SPR   0x2D
#define MT25Q_CMD_WRITE_SPR  0x2C
#define MT25Q_CMD_READ_FLAGS 0x70
#define MT25Q_CMD_CLEAR_FLAGS 0x50
#define MT25Q_SPR_PASSWORD_MODE 0xFFFB /* bit 2 clear, bit 1 and the rest set */
/* The Global Freeze Bit set means the protection is frozen, so the gate is
 * shut. This is the polarity the command names imply, and the one the write
 * side of this part assumes: the close writes the bit. If silicon says
 * otherwise it is this line that changes, and a wrong guess shows up as an
 * open that refuses rather than as a part that cannot be recovered.
 */
#define MT25Q_GFB_FROZEN 0x01
#define MT25Q_SPR_LOCKDOWN_BIT  BIT(1)
#define MT25Q_SPR_PASSWORD_BIT  BIT(2)
#define MT25Q_FLAG_PROTECTION   BIT(1)
#define MT25Q_FLAG_PROGRAM_FAIL BIT(4)
#define MT25Q_FLAG_ERASE_FAIL   BIT(5)

/* "0 = Lock enabled", the opposite of the other three parts. */
static int mt25q_read_lock(uint32_t addr, bool *locked)
{
	uint8_t raw;
	int rc = generic_read_lock_raw(addr, &raw);

	if (rc == 0) {
		*locked = (raw & 0x01) == 0;
	}

	return rc;
}

static int mt25q_read_spr(uint16_t *spr)
{
	uint8_t raw[2];
	int rc = read_reg(MT25Q_CMD_READ_SPR, raw, sizeof(raw));

	if (rc == 0) {
		*spr = raw[0] | ((uint16_t)raw[1] << 8);
	}

	return rc;
}

static int mt25q_read_mode(bool *enabled)
{
	uint16_t spr;
	int rc = mt25q_read_spr(&spr);

	if (rc == 0) {
		*enabled = (spr & MT25Q_SPR_PASSWORD_BIT) == 0;
	}

	return rc;
}

static int mt25q_read_password(uint8_t pw[PASSWORD_LEN])
{
	return generic_read_password(pw, 0, 0);
}

static int mt25q_enable_mode(void)
{
	/* Byte order of the register write is the one thing the datasheet
	 * leaves open. Getting it wrong writes FFh to the low byte, which
	 * clears nothing, so the caller's read back of the mode catches it
	 * rather than the part burning something unintended.
	 */
	uint8_t value[2] = {
		MT25Q_SPR_PASSWORD_MODE & 0xFF,
		MT25Q_SPR_PASSWORD_MODE >> 8,
	};
	uint8_t pw[PASSWORD_LEN];
	int rc;

	BUILD_ASSERT((MT25Q_SPR_PASSWORD_MODE & MT25Q_SPR_LOCKDOWN_BIT) != 0,
		     "clearing Sector Protection Register bit 1 would foreclose "
		     "password protection permanently");

	rc = mt25q_read_password(pw);
	if (rc < 0) {
		return rc;
	}

	if (password_is_factory_default(pw)) {
		/* The gate could never be opened again. */
		return -EPERM;
	}

	return write_reg(MT25Q_CMD_WRITE_SPR, value, sizeof(value));
}

static int mt25q_read_gate(bool *open)
{
	uint8_t gfb;
	int rc = read_reg(MT25Q_CMD_READ_GFB, &gfb, sizeof(gfb));

	if (rc == 0) {
		*open = (gfb & MT25Q_GFB_FROZEN) == 0;
	}

	return rc;
}

static int mt25q_open_gate(const uint8_t pw[PASSWORD_LEN])
{
	/* Unlock Password takes no Write Enable. */
	return generic_present_password(pw, 0, false);
}

static int mt25q_close_gate(void)
{
	return send_cmd(MT25Q_CMD_WRITE_GFB, FSX_WREN | FSX_WAIT);
}

static int mt25q_write_password(const uint8_t pw[PASSWORD_LEN])
{
	return generic_write_password(pw, 0);
}

static int mt25q_check_errors(void)
{
	uint8_t flags;
	int rc = read_reg(MT25Q_CMD_READ_FLAGS, &flags, sizeof(flags));

	if (rc < 0) {
		return rc;
	}

	if (flags & (MT25Q_FLAG_PROTECTION | MT25Q_FLAG_PROGRAM_FAIL |
		     MT25Q_FLAG_ERASE_FAIL)) {
		return -EIO;
	}

	return 0;
}

static int mt25q_clear_errors(void)
{
	/* A protection error leaves Write Enable set and Write Disable will
	 * not clear it, so the flag clear has to come first.
	 */
	int rc = send_cmd(MT25Q_CMD_CLEAR_FLAGS, 0);

	if (rc < 0) {
		return rc;
	}

	return send_cmd(CMD_WRDI, 0);
}

/* ---------------------------------------------- Macronix MX25U51245G ------ */

/* Advanced Sector Protection has to be switched on with WPSEL, which is
 * one-way, before the solid protection bit commands do anything at all: until
 * then they are accepted and ignored. The gate is Lock Register bit 6, which
 * has no write-to-close in password mode, so a reset is the close.
 */
#define MX25U_JEDEC_ID      0xC2253A
#define MX25U_CMD_READ_LR   0x2D
#define MX25U_CMD_WRITE_LR  0x2C
#define MX25U_CMD_READ_SCUR 0x2B
#define MX25U_CMD_WPSEL     0x68
#define MX25U_CMD_GBULK     0x98
#define MX25U_LR_PASSWORD_MODE 0xFFFB /* bit 2 clear, bit 6 set */
#define MX25U_LR_PASSWORD_BIT  BIT(2)
#define MX25U_LR_GATE_BIT      BIT(6)
#define MX25U_SCUR_WPSEL_BIT   BIT(7)
#define MX25U_SCUR_P_FAIL_BIT  BIT(5)
#define MX25U_SCUR_E_FAIL_BIT  BIT(6)

static int mx25u_read_lr(uint16_t *lr)
{
	uint8_t raw[2];
	int rc = read_reg(MX25U_CMD_READ_LR, raw, sizeof(raw));

	if (rc == 0) {
		*lr = raw[0] | ((uint16_t)raw[1] << 8);
	}

	return rc;
}

static int mx25u_write_lr(uint16_t value)
{
	uint8_t raw[2] = {value & 0xFF, value >> 8};

	if ((value & MX25U_LR_PASSWORD_BIT) && !(value & MX25U_LR_GATE_BIT)) {
		/* Clearing the gate bit outside password mode freezes every
		 * solid protection bit permanently.
		 */
		return -EPERM;
	}

	return write_reg(MX25U_CMD_WRITE_LR, raw, sizeof(raw));
}

static int mx25u_read_scur(uint8_t *scur)
{
	return read_reg(MX25U_CMD_READ_SCUR, scur, 1);
}

static int mx25u_read_mode(bool *enabled)
{
	uint16_t lr;
	int rc = mx25u_read_lr(&lr);

	if (rc == 0) {
		*enabled = (lr & MX25U_LR_PASSWORD_BIT) == 0;
	}

	return rc;
}

static int mx25u_read_gate(bool *open)
{
	uint16_t lr;
	int rc = mx25u_read_lr(&lr);

	if (rc == 0) {
		*open = (lr & MX25U_LR_GATE_BIT) != 0;
	}

	return rc;
}

static int mx25u_open_gate(const uint8_t pw[PASSWORD_LEN])
{
	uint8_t scur;
	int rc = generic_present_password(pw, 4, true);

	if (rc < 0) {
		return rc;
	}

	rc = mx25u_read_scur(&scur);
	if (rc < 0) {
		return rc;
	}

	if (scur & MX25U_SCUR_P_FAIL_BIT) {
		/* A wrong password costs a fixed penalty before the next
		 * attempt is accepted.
		 */
		k_busy_wait(PASSWORD_SETTLE_US);
		return -EACCES;
	}

	return 0;
}

static int mx25u_close_gate(void)
{
	return flash_secure_soft_reset();
}

static int mx25u_read_password(uint8_t pw[PASSWORD_LEN])
{
	return generic_read_password(pw, 4, 8);
}

static int mx25u_write_password(const uint8_t pw[PASSWORD_LEN])
{
	return generic_write_password(pw, 4);
}

static int mx25u_pre_provision(void)
{
	uint8_t scur;
	int rc = mx25u_read_scur(&scur);

	if (rc < 0) {
		return rc;
	}

	if (scur & MX25U_SCUR_WPSEL_BIT) {
		return 0;
	}

	return send_cmd(MX25U_CMD_WPSEL, FSX_WREN | FSX_WAIT);
}

static int mx25u_enable_mode(void)
{
	uint8_t pw[PASSWORD_LEN];
	int rc = mx25u_read_password(pw);

	if (rc < 0) {
		return rc;
	}

	if (password_is_factory_default(pw)) {
		return -EPERM;
	}

	return mx25u_write_lr(MX25U_LR_PASSWORD_MODE);
}

static int mx25u_prepare_writable(void)
{
	uint8_t scur;
	int rc = mx25u_read_scur(&scur);

	if (rc < 0) {
		return rc;
	}

	if (!(scur & MX25U_SCUR_WPSEL_BIT)) {
		/* Without advanced sector protection there are no dynamic
		 * protection bits to clear.
		 */
		return 0;
	}

	/* Under WPSEL every block powers up with its volatile dynamic
	 * protection bit set, so nothing is writable until they are cleared.
	 */
	return send_cmd(MX25U_CMD_GBULK, FSX_WREN | FSX_WAIT);
}

static int mx25u_check_errors(void)
{
	uint8_t scur;
	int rc = mx25u_read_scur(&scur);

	if (rc < 0) {
		return rc;
	}

	if (scur & (MX25U_SCUR_P_FAIL_BIT | MX25U_SCUR_E_FAIL_BIT)) {
		return -EIO;
	}

	return 0;
}

/* --------------------------------------------- GigaDevice GD25LF512MF ----- */

/* The gate is the password verify flag, which any mismatching password
 * clears, so this part has an explicit close that needs no reset. That flag
 * is only consulted once password mode is on, so a closed gate on an
 * unprovisioned part protects nothing.
 */
#define GD25_JEDEC_ID       0xC8631A
#define GD25_CMD_READ_SR3   0x15
#define GD25_CMD_WRITE_SR3  0x11
#define GD25_CMD_READ_FLAGS 0x70
#define GD25_CMD_CLEAR_FLAGS 0x30
#define GD25_SR3_PASSWORD_BIT BIT(2)
#define GD25_FLAG_GATE_BIT    BIT(2)
#define GD25_FLAG_ERASE_ERROR BIT(0)
#define GD25_FLAG_PROGRAM_ERROR BIT(1)

static int gd25_read_flags(uint8_t *flags)
{
	return read_reg(GD25_CMD_READ_FLAGS, flags, 1);
}

static int gd25_read_mode(bool *enabled)
{
	uint8_t sr3;
	int rc = read_reg(GD25_CMD_READ_SR3, &sr3, 1);

	if (rc == 0) {
		*enabled = (sr3 & GD25_SR3_PASSWORD_BIT) != 0;
	}

	return rc;
}

static int gd25_read_gate(bool *open)
{
	uint8_t flags;
	int rc = gd25_read_flags(&flags);

	if (rc == 0) {
		*open = (flags & GD25_FLAG_GATE_BIT) != 0;
	}

	return rc;
}

static int gd25_open_gate(const uint8_t pw[PASSWORD_LEN])
{
	return generic_present_password(pw, 0, true);
}

static int gd25_close_gate(void)
{
	/* Any mismatching password clears the verify flag. Deliberately not
	 * the real password, and deliberately not all ones, which is what an
	 * unprovisioned part holds.
	 */
	static const uint8_t wrong[PASSWORD_LEN] = {
		0x5A, 0x5A, 0x5A, 0x5A, 0x5A, 0x5A, 0x5A, 0x5A,
	};

	return generic_present_password(wrong, 0, true);
}

static int gd25_read_password(uint8_t pw[PASSWORD_LEN])
{
	return generic_read_password(pw, 0, 0);
}

static int gd25_write_password(const uint8_t pw[PASSWORD_LEN])
{
	return generic_write_password(pw, 0);
}

static int gd25_enable_mode(void)
{
	uint8_t pw[PASSWORD_LEN];
	uint8_t sr3;
	int rc = gd25_read_password(pw);

	if (rc < 0) {
		return rc;
	}

	if (password_is_factory_default(pw)) {
		return -EPERM;
	}

	rc = read_reg(GD25_CMD_READ_SR3, &sr3, 1);
	if (rc < 0) {
		return rc;
	}

	sr3 |= GD25_SR3_PASSWORD_BIT;

	return write_reg(GD25_CMD_WRITE_SR3, &sr3, 1);
}

static int gd25_check_errors(void)
{
	uint8_t flags;
	int rc = gd25_read_flags(&flags);

	if (rc < 0) {
		return rc;
	}

	if (flags & (GD25_FLAG_ERASE_ERROR | GD25_FLAG_PROGRAM_ERROR)) {
		return -EIO;
	}

	return 0;
}

static int gd25_clear_errors(void)
{
	int rc = send_cmd(GD25_CMD_CLEAR_FLAGS, 0);

	if (rc < 0) {
		return rc;
	}

	/* Measured: a refused program leaves Write Enable set on this part as
	 * it does on Micron, so drop it rather than leave the part armed.
	 */
	return send_cmd(CMD_WRDI, 0);
}

/* ------------------------------------------------- Winbond W25Q51RW ------- */

/* Shares its JEDEC ID with the W25Q512NW, which has none of this: no
 * password, no non-volatile individual block protection. The lock register
 * reads back on the part that has it and not on the one that does not.
 */
#define W25Q_JEDEC_ID      0xEF6020
#define W25Q_CMD_READ_LR   0x45
#define W25Q_CMD_WRITE_LR  0x2C
#define W25Q_LR_PASSWORD_BIT BIT(2)
#define W25Q_LR_GATE_BIT     BIT(6)

static int w25q_read_lr(uint8_t *lr)
{
	return read_reg(W25Q_CMD_READ_LR, lr, 1);
}

static int w25q_write_lr(uint8_t value)
{
	/* The datasheet shows the data byte sent twice. */
	uint8_t raw[2] = {value, value};

	if ((value & W25Q_LR_PASSWORD_BIT) && !(value & W25Q_LR_GATE_BIT)) {
		/* Clearing the gate bit while password mode is still off
		 * freezes non-volatile block protection permanently, with no
		 * password escape.
		 */
		return -EPERM;
	}

	return write_reg(W25Q_CMD_WRITE_LR, raw, sizeof(raw));
}

static bool w25q_supported(void)
{
	uint8_t lr;

	/* The part without protection does not define this register, so the
	 * bus floats high. Every W25Q51RW measured on a Galaxy answered 44h
	 * unprovisioned, and a provisioned one with the gate shut reads 00h,
	 * so all-ones is the only value that means anything here. A bus that
	 * is not answering reads the same way, which errs towards reporting
	 * no protection rather than towards trusting it.
	 */
	return w25q_read_lr(&lr) == 0 && lr != 0xFF;
}

static int w25q_read_mode(bool *enabled)
{
	uint8_t lr;
	int rc = w25q_read_lr(&lr);

	if (rc == 0) {
		*enabled = (lr & W25Q_LR_PASSWORD_BIT) == 0;
	}

	return rc;
}

static int w25q_read_gate(bool *open)
{
	uint8_t lr;
	int rc = w25q_read_lr(&lr);

	if (rc == 0) {
		*open = (lr & W25Q_LR_GATE_BIT) != 0;
	}

	return rc;
}

static int w25q_open_gate(const uint8_t pw[PASSWORD_LEN])
{
	return generic_present_password(pw, 4, true);
}

static int w25q_close_gate(void)
{
	return flash_secure_soft_reset();
}

static int w25q_read_password(uint8_t pw[PASSWORD_LEN])
{
	return generic_read_password(pw, 4, 8);
}

static int w25q_write_password(const uint8_t pw[PASSWORD_LEN])
{
	return generic_write_password(pw, 4);
}

static int w25q_enable_mode(void)
{
	uint8_t pw[PASSWORD_LEN];
	uint8_t lr;
	int rc = w25q_read_password(pw);

	if (rc < 0) {
		return rc;
	}

	if (password_is_factory_default(pw)) {
		return -EPERM;
	}

	rc = w25q_read_lr(&lr);
	if (rc < 0) {
		return rc;
	}

	return w25q_write_lr((lr & ~W25Q_LR_PASSWORD_BIT) | W25Q_LR_GATE_BIT);
}

/* ------------------------------------------------------------- the table -- */

static const struct flash_secure_part_ops part_ops[] = {
	{
		.jedec_id = MT25Q_JEDEC_ID,
		.id = FLASH_SECURE_PART_MT25Q,
		.name = "Micron MT25QU512ABB",
		.provisionable = IS_ENABLED(CONFIG_TT_BH_ARC_FLASH_SECURE_PROVISION_MT25Q),
		.supported = supported_always,
		.read_mode = mt25q_read_mode,
		.enable_mode = mt25q_enable_mode,
		.read_gate = mt25q_read_gate,
		.open_gate = mt25q_open_gate,
		.close_gate = mt25q_close_gate,
		.write_password = mt25q_write_password,
		.read_password = mt25q_read_password,
		.lock_block = generic_lock_block,
		.unlock_all = generic_unlock_all,
		.read_lock = mt25q_read_lock,
		.check_errors = mt25q_check_errors,
		.clear_errors = mt25q_clear_errors,
		.unlock_all_timeout_ms = UNLOCK_ALL_TIMEOUT_MS,
	},
	{
		.jedec_id = MX25U_JEDEC_ID,
		.id = FLASH_SECURE_PART_MX25U,
		.name = "Macronix MX25U51245G",
		/* Not yet: the solid protection bits cannot be exercised at
		 * all until WPSEL is burned, which is one-way, so nothing
		 * about them has been seen working on silicon.
		 */
		.provisionable = false,
		.supported = supported_always,
		.pre_provision = mx25u_pre_provision,
		.read_mode = mx25u_read_mode,
		.enable_mode = mx25u_enable_mode,
		.read_gate = mx25u_read_gate,
		.open_gate = mx25u_open_gate,
		.close_gate = mx25u_close_gate,
		.write_password = mx25u_write_password,
		.read_password = mx25u_read_password,
		.lock_block = generic_lock_block,
		.unlock_all = generic_unlock_all,
		.read_lock = generic_read_lock,
		.prepare_writable = mx25u_prepare_writable,
		.check_errors = mx25u_check_errors,
		.unlock_all_timeout_ms = UNLOCK_ALL_TIMEOUT_MS,
	},
	{
		.jedec_id = GD25_JEDEC_ID,
		.id = FLASH_SECURE_PART_GD25,
		.name = "GigaDevice GD25LF512MF",
		/* Not yet: which status register 3 bit enables password mode
		 * is reported two different ways in one datasheet.
		 */
		.provisionable = false,
		.supported = supported_always,
		.read_mode = gd25_read_mode,
		.enable_mode = gd25_enable_mode,
		.read_gate = gd25_read_gate,
		.open_gate = gd25_open_gate,
		.close_gate = gd25_close_gate,
		.write_password = gd25_write_password,
		.read_password = gd25_read_password,
		.lock_block = generic_lock_block,
		.unlock_all = generic_unlock_all,
		.read_lock = generic_read_lock,
		.check_errors = gd25_check_errors,
		.clear_errors = gd25_clear_errors,
		.unlock_all_timeout_ms = UNLOCK_ALL_TIMEOUT_MS,
	},
	{
		.jedec_id = W25Q_JEDEC_ID,
		.id = FLASH_SECURE_PART_W25Q,
		.name = "Winbond W25Q51RW",
		/* Not yet: whether Advanced Chip Erase and factory mode
		 * respect non-volatile block protection is untested, and
		 * either would be a way straight through it.
		 */
		.provisionable = false,
		.supported = w25q_supported,
		.read_mode = w25q_read_mode,
		.enable_mode = w25q_enable_mode,
		.read_gate = w25q_read_gate,
		.open_gate = w25q_open_gate,
		.close_gate = w25q_close_gate,
		.write_password = w25q_write_password,
		.read_password = w25q_read_password,
		.lock_block = generic_lock_block,
		.unlock_all = generic_unlock_all,
		.read_lock = generic_read_lock,
		.unlock_all_timeout_ms = UNLOCK_ALL_TIMEOUT_MS,
	},
};

const struct flash_secure_part_ops *flash_secure_find_part(uint32_t jedec_id)
{
	for (size_t i = 0; i < ARRAY_SIZE(part_ops); i++) {
		if (part_ops[i].jedec_id == jedec_id) {
			return &part_ops[i];
		}
	}

	return NULL;
}
