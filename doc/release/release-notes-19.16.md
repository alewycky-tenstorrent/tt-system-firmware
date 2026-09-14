# v19.16.0

Major enhancements with this release include:

- Hardware write protection for the SMC SPI flash, so a cloud host can stop a tenant rewriting the firmware.

## What's Changed

## Blackhole

### SPI Flash Write Protection

Blackhole has no fence between a tenant and the SPI controller: anything with PCIe access to the chip, or control of a kernel running on a Tensix core, can drive the controller over the on-die NOC and rewrite the SMC's EEPROM. On a machine rented to one client after another, a client that can write the flash can leave something behind for the next one.

The flash chip itself is the only thing that can refuse. This release adds a service that uses the chip's own password protection: the owner sets a password and closes the array before handing the machine over, and opens it again with that password to update the firmware.

Everything below `0xC00000` is protected as one unit. Above it, the calibration and storage regions stay writable, because the firmware writes them while the machine is rented out — and so can a tenant, so nothing stored there is trusted.

Four new messages report and change the state:

| Message | Code |
| ------- | ---- |
| `TT_SMC_MSG_FLASH_SECURE_STATUS` | `0xC8` |
| `TT_SMC_MSG_FLASH_SECURE_OPEN` | `0xC9` |
| `TT_SMC_MSG_FLASH_SECURE_CLOSE` | `0xCA` |
| `TT_SMC_MSG_FLASH_SECURE_PROVISION` | `0xCB` |

Three telemetry tags report the result. Two of them are a single bit, for readers that want an answer rather than a description:

| Tag | Meaning |
| --- | ------- |
| 83 `TAG_CLOUD_READY` | 1 when this chip may be handed to an untrusted tenant, 0 otherwise |
| 82 `TAG_FLASH_SECURE` | 1 when the firmware region of the flash cannot be written, 0 otherwise |
| 81 `TAG_FLASH_SECURITY` | the packed detail, for working out why the other two are 0 |

`TAG_CLOUD_READY` is the one a cloud host checks before starting a client. It is more than the flash: it also requires that the bootloader has accepted the running image, that nothing above the lock boundary is protected, and that every init stage completed. **0 is always the safe reading** — a firmware that cannot tell reports 0, and a firmware too old to have the tag reports nothing, which a reader must treat the same way. What the tag asserts can only grow, so a later firmware may refuse a machine this one accepted, never the other way round.

**Nothing is protected until an owner asks for it**, and no part is provisionable in a default build: each of the four fitted flash parts still has an ambiguity in its one-way provisioning path that has not been settled against silicon. A default build reads and reports protection, which is safe on all four. See the [flash write protection documentation](https://github.com/tenstorrent/tt-system-firmware/tree/main/doc/services/flash_security/index.rst).

### Flash writes are verified

A flash block covered by hardware write protection accepts a program or an erase, reports no error, and discards it. Measured on Micron, GigaDevice and Winbond parts, the write-in-progress bit is never seen busy afterwards, and Winbond raises no error flag at all. `WRITE_EEPROM` therefore reads every sector back after writing it rather than trusting the driver's polling.

`WRITE_EEPROM` also now rejects a length of zero, and a span that would run off the end of the device, with a new exit code 3.

### Boot no longer resets when the image cannot be confirmed

If `boot_write_img_confirmed()` failed, `main()` returned and the board reset on the watchdog. With the flash array closed that write cannot succeed at all, which would have made a reset loop. The firmware now logs it and carries on; the unconfirmed state stays visible to the host.

## Flash map

The `storage` partition has moved from `0x500000` (59 MB) to `0xD00000` (51 MB), and a 64 KB `lockbnd` guard partition has been added at `0xC00000`. See the [19.16 Migration Guide](https://github.com/tenstorrent/tt-system-firmware/tree/main/doc/release/migration-guide-19.16.md).
