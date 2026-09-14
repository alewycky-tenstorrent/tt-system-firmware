# 19.16.0

## Migration Guide

This document lists recommended and required changes for those migrating from the previous v19.15.0 firmware release to the new 19.16.0 firmware release.

## Required: the storage partition has moved

The SPI flash map now reserves everything below `0xC00000` for the firmware, so that the flash chip's own write protection can cover it as one unit.

| Partition | 19.15 | 19.16 |
| --------- | ----- | ----- |
| `lockbnd` | — | `0xC00000`, 64 KB |
| `storage` | `0x500000`, 59 MB | `0xD00000`, 51 MB |

`lockbnd` is a guard: the chip protects 64 KB blocks, so nothing writable may share a block with something protected.

### What you must do

- **Anything that addressed `storage` by its absolute offset** has to use the new one. Code that uses `PARTITION_OFFSET(storage)` needs no change.
- **Anything stored in the old `storage` region is not migrated.** The region between `0x500000` and `0xC00000` is now reserved for future fixed partitions, and will be write-protected on a board whose owner has closed it.
- **New fixed partitions** go below `lockbnd`. A partition with a `binary-path` that runs past the boundary is now a build failure.

## Required: WRITE_EEPROM exit code 3

`TT_SMC_MSG_WRITE_EEPROM` has a new exit code 3, for a request that does not describe a writable span of the device. A request with a length of zero, which used to be a silent success, now returns it. Codes 1 and 2 are unchanged.

Writes are also verified by reading them back, so a write that the chip accepts and discards — which is what a hardware-protected block does, with no error flag and without ever reporting itself busy — now fails rather than reporting success.

## Recommended: check the flash protection state

Telemetry tag 81 and `TT_SMC_MSG_FLASH_SECURE_STATUS` (`0xC8`) report whether the flash is protected. Nothing is protected until an owner provisions a board, so on existing boards this reports "not provisioned".

Before provisioning anything, read the [flash write protection documentation](https://github.com/tenstorrent/tt-system-firmware/tree/main/doc/services/flash_security/index.rst). Setting a password is one-way and **there is no recovery from a lost one** — the repair is to replace the flash chip.

## Note: CONFIG_TT_MSGQUEUE_NUM_MSG_CODES

The message handler table grew from 200 to 256 entries, so that the whole byte of command code space is usable. A handler registered at 200 or above was previously dropped without a word. This costs 224 bytes of RAM.
