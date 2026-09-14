/*
 * Copyright (c) 2026 Tenstorrent AI ULC
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef LIB_TENSTORRENT_BH_ARC_FLASH_SECURE_PARTS_H_
#define LIB_TENSTORRENT_BH_ARC_FLASH_SECURE_PARTS_H_

#include <stdbool.h>
#include <stdint.h>

#include "flash_secure.h"

/**
 * @brief What one flash part needs to report and change its protection.
 *
 * Every part implements the same scheme: non-volatile per-block protection
 * that is set one block at a time and cleared only all at once, a volatile
 * gate that decides whether that protection may be changed, a 64 bit
 * password that is the only thing that opens the gate, and a one-way step
 * that puts the part in password mode for good. Only the opcodes differ,
 * which is why they all live in one file.
 */
struct flash_secure_part_ops {
	/** @brief JEDEC ID, packed as 0x00MMTTCC. */
	uint32_t jedec_id;
	/** @brief Which part this is. */
	enum flash_secure_part id;
	/** @brief Human readable name, for logs. */
	const char *name;
	/** @brief Whether this firmware will set protection on this part.
	 *
	 * False where the datasheet left something ambiguous that has not yet
	 * been settled against silicon. Reading protection is safe either way;
	 * setting it on a guess is not, because the steps are one-way.
	 */
	bool provisionable;

	/** @brief Whether this chip has password protection at all.
	 *
	 * Parts that share a JEDEC ID with a variant that does not.
	 */
	bool (*supported)(void);
	/** @brief One-way step needed before the protection commands do
	 * anything. NULL where there is none.
	 */
	int (*pre_provision)(void);

	/** @brief Whether password mode has been enabled. */
	int (*read_mode)(bool *enabled);
	/** @brief Enable password mode. One-way. */
	int (*enable_mode)(void);

	/** @brief Whether the protection may currently be changed. */
	int (*read_gate)(bool *open);
	/** @brief Present the password. */
	int (*open_gate)(const uint8_t pw[8]);
	/** @brief Stop the protection being changed. */
	int (*close_gate)(void);

	/** @brief Set the password. Only possible before password mode is on. */
	int (*write_password)(const uint8_t pw[8]);
	/** @brief Read the password back, to check it was written. */
	int (*read_password)(uint8_t pw[8]);

	/** @brief Protect the block containing @p addr. */
	int (*lock_block)(uint32_t addr);
	/** @brief Clear the protection on every block. */
	int (*unlock_all)(void);
	/** @brief Whether the block containing @p addr is protected. */
	int (*read_lock)(uint32_t addr, bool *locked);

	/** @brief Clear volatile protection the part powers up with. */
	int (*prepare_writable)(void);

	/** @brief Describe a sticky program or erase error, 0 if none.
	 * NULL on parts that report none.
	 */
	int (*check_errors)(void);
	/** @brief Clear a sticky error. NULL where check_errors is NULL. */
	int (*clear_errors)(void);

	/** @brief How long clearing every block can take. */
	uint32_t unlock_all_timeout_ms;
};

/**
 * @brief Read the chip's JEDEC ID, packed as 0x00MMTTCC
 */
int flash_secure_read_jedec_id(uint32_t *jedec_id);

/**
 * @brief Find the part with this JEDEC ID, NULL if it is not one we know
 */
const struct flash_secure_part_ops *flash_secure_find_part(uint32_t jedec_id);

#endif /* LIB_TENSTORRENT_BH_ARC_FLASH_SECURE_PARTS_H_ */
