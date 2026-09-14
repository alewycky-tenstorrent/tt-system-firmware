Flash Write Protection
======================

Blackhole has no fence between a tenant and the SPI controller. Anything with
PCIe access to the chip, or control of a kernel running on a Tensix core, can
drive the controller over the on-die NOC and rewrite the SMC's EEPROM. A cloud
host rents the same machine to one client after another, so a client that can
write the flash can leave something behind for the next one.

The flash chip itself is the only thing in the system that can refuse. This
service uses the chip's own password protection: the owner sets a password and
closes the array before handing the machine over, and opens it again with that
password when they want to update the firmware.

What a closed array does not prevent
------------------------------------
Closing the array stops writes to the firmware. It does not stop:

* **Writes above the lock boundary.** The calibration and storage regions stay
  writable by design, because the firmware writes them while the machine is
  rented out. A tenant can write them too. Nothing stored there is trusted:
  every reader checks a CRC, keeps an A/B pair, and tolerates the region being
  garbage.
* **Changes to the chip's power-up configuration.** On Micron, GigaDevice and
  Winbond parts the non-volatile configuration registers are outside the
  password scheme, so a tenant can leave the chip configured to come up in a
  mode the bootrom does not expect. That is a denial of service, not a way to
  run code. Recovering from it needs the out-of-band SPI path on the UBB CPLD.
  Macronix parts are not exposed to this.
* **Reads.** The flash is readable by anyone who can reach the controller.
  Nothing secret is stored in it.
* **Anything at all before an owner provisions the part.** A board out of the
  factory has no password and protects nothing.

The map
-------
There is one boundary, and it is the same on every device size:

.. code-block::

   0x000000  bootrom data, bootloaders, firmware images, board config
             ...                                          protected as one
   0xBFFFFF                                               unit when closed
   --------- FLASH_LOCK_BOUNDARY = 0xC00000 --------------------------------
   0xC00000  lockbnd, a 64 KB guard so nothing writable shares a
             protection block with the last protected partition
   0xD00000  storage, to the end of the device            always writable

The flash chip protects 64 KB blocks, so the boundary has to fall on one and
nothing writable may share a block with something protected. That is what the
guard partition is for. ``lockbnd`` also names the address: the boundary is
taken from the flash map, and a build whose partitions run past it fails to
compile.

Partitions holding a binary all sit below the boundary. New fixed partitions
go in the space between the last image and ``lockbnd``.

The parts
---------
Four SPI flash parts ship on Blackhole Galaxy, and all four implement the same
scheme, differing only in opcodes and bit positions:

* non-volatile per-block protection, set one block at a time and cleared only
  all at once,
* a volatile gate that decides whether that protection may be changed, which
  shuts on every reset,
* a 64-bit password, which is the only thing that opens the gate,
* a one-way step that puts the part into password mode for good.

============================  ==========  ================================
Part                          JEDEC ID    Notes
============================  ==========  ================================
Micron MT25QU512ABB           ``20bb20``  The gate is the Global Freeze Bit
                                          and has an explicit close.
Macronix MX25U51245G          ``c2253a``  Protection does nothing until
                                          WPSEL is burned, which is
                                          one-way. Every block then powers
                                          up volatile-protected and has to
                                          be released before any write.
GigaDevice GD25LF512MF        ``c8631a``  The gate is a verify flag that
                                          any wrong password clears, so
                                          the close needs no reset.
Winbond W25Q51RW              ``ef6020``  Shares its JEDEC ID with the
                                          W25Q512NW, which has none of
                                          this. Told apart by whether the
                                          lock register reads back.
============================  ==========  ================================

Only one file names an opcode: :file:`lib/tenstorrent/bh_arc/flash_secure_parts.c`.

Provisioning is off by default
------------------------------
No part is provisionable in a default build. Every one of them still has
something in its one-way path that its datasheet left ambiguous and that has
not been settled against silicon, and a wrong guess on a one-way step cannot
be undone. Reading and reporting protection is safe on all four and is what a
default build does.

``CONFIG_TT_BH_ARC_FLASH_SECURE_PROVISION_MT25Q`` turns provisioning on for
Micron parts. Turn it on only for a part you are willing to lose, until the
bench has answered the byte order of the Sector Protection Register write and
the polarity of the Global Freeze Bit. See
:file:`scripts/flash_secure_bench/README.md`.

Messages
--------
============================================  =====  ==========================
Message                                       Code   Carries
============================================  =====  ==========================
``TT_SMC_MSG_FLASH_SECURE_STATUS``            0xC8   nothing
``TT_SMC_MSG_FLASH_SECURE_OPEN``              0xC9   8-byte password
``TT_SMC_MSG_FLASH_SECURE_CLOSE``             0xCA   8-byte password
``TT_SMC_MSG_FLASH_SECURE_PROVISION``         0xCB   8-byte password, magic
============================================  =====  ==========================

``STATUS`` always succeeds; the state is in the reply. ``data[1]`` is the JEDEC
ID, ``data[2]`` the packed state described under telemetry tag 81 below, and
``data[3]`` the protected block counts, below the boundary in the low half and
above it in the high half, and ``data[4]`` the same readiness bit telemetry tag
83 carries, so a caller that reaches the chip through messages and one that
reads telemetry get the same answer to the same question.

The other three return:

=====  =====================================================================
Code   Meaning
=====  =====================================================================
0      done
1      the chip did not answer
2      the chip is not one this firmware can protect
3      the password was not accepted, or is not one we will set
4      refused: the image is unconfirmed, the part is not provisionable, or
       a block would not take protection
5      the chip already has a password set
6      the request did not carry ``FLASH_SECURE_PROVISION_MAGIC``
7      the chip has no password set, so there is nothing to open or close
=====  =====================================================================

The password crosses the host interface in the clear. Only send one while the
machine belongs to whoever is sending it, and only after a hard reset that has
evicted every tenant, because a tenant that is still running can read the
message queue.

Telemetry
---------
Three tags. Two of them are one bit each, for readers that want an answer
rather than a description.

``TAG_CLOUD_READY`` (83) is **1 when this chip may be handed to an untrusted
tenant, and 0 otherwise**. It is the one a host checks before starting a
client. It is 1 only when all of:

* the firmware region of the flash cannot be written,
* the bootloader has accepted the running image, so the protection survives
  the next reset without the bootloader needing to write,
* nothing above the lock boundary is protected, so the firmware can still
  write the region it has to write while the chip is rented,
* every init stage completed, which is the same test ``bh_arc_init_end()``
  uses to decide between ``kHwInitDone`` and ``kHwInitError``.

**0 is always the safe reading.** A firmware that cannot tell reports 0, and a
firmware too old to have the tag reports nothing at all, which a reader must
also treat as 0. What the tag asserts can only grow, so a later firmware may
refuse a machine this one accepted, never the other way round: code that
trusts the bit gets stricter checks without changing.

When it reads 0, ``TAG_FLASH_SECURITY`` and ``error_status0`` say why.

``TAG_FLASH_SECURE`` (82) is 1 when the firmware region of the flash cannot be
written, and 0 otherwise. It is the single fact out of the packed word below
that a reader usually wants, and it is deliberately narrower than readiness: a
chip can have a perfectly protected flash and still not be fit to rent out.

Tag 81 carries the packed state:

=========  =============================================================
Bits       Meaning
=========  =============================================================
3:0        which part, ``enum flash_secure_part``
4          a password has been set
5          the protection can currently be changed
6          the array below the boundary cannot be written
7          the running image has been confirmed to the bootloader
11:8       why bit 6 is clear, ``enum flash_secure_reason``
12         this firmware will set protection on this part, not only read it
=========  =============================================================

Boot
----
The probe runs once from ``InitSpiFS`` and never fails the boot: a chip whose
protection cannot be read is a chip that is not protected, which is no reason
to refuse to start. A board that has a password set but is not protected sets
``INIT_STAGE_FLASH_SECURE`` in ``error_status0``, which is the case of a reset
that landed between an open and a close. Closing again repairs it.

An unprovisioned board records nothing, because that is the normal state of a
board nobody has asked to protect.

Tools
-----
``tt-flash secure {status,open,close,provision}`` is the tool for this.

:file:`scripts/flash_secure.py` is the same four operations with no
dependencies at all: the tenstorrent kernel module and this firmware, nothing
else. All four are single ARC messages, so it talks to ``/dev/tenstorrent/N``
through one ioctl and never touches the NOC. Use it where tt-flash is not
installed or not wanted, which includes bring-up hosts, CI runners, and a
machine whose flash you are about to protect.

.. code-block:: console

   $ ./scripts/flash_secure.py status
   Device 0: Micron MT25Q (0x20bb20) no password has been set on this chip
           ready for a tenant: NO
           password set: False, array open: False, image confirmed: True
           protected blocks: 0 below the boundary, 0 above it

Both tools read the password from a file, ``$TT_FLASH_SECURE_PASSWORD``, or a
prompt, never from the command line, which every process on the machine can
see. Both want ``--trusted-window`` before sending one, and
``--yes-provision-is-permanent`` before setting one.

``./scripts/flash_secure.py selftest`` checks the message encoding and the
refusals against a fake chip, so the script can be exercised without hardware.

Provisioning a board
--------------------
1. Reset the machine out of band, so no tenant is running.
2. ``tt-flash secure provision``, or ``scripts/flash_secure.py provision``,
   with a password you have stored somewhere you
   will still have it in three years. **There is no way to recover a part whose
   password is lost. The only repair is to replace the chip**, which on UBB
   means swapping a socketed part and on a PCIe card means the board.
3. Confirm with ``tt-flash secure status`` that the reply says protected.

Updating firmware on a protected board
--------------------------------------
1. Evict the tenants and reset the machine out of band.
2. ``tt-flash secure open``.
3. ``tt-flash`` as usual, then reset.
4. Wait for ``STATUS`` to report the image confirmed. On PCIe cards, reboot the
   DMC first.
5. ``tt-flash secure close``.

``CLOSE`` refuses while the image is unconfirmed, because closing over an
image the bootloader has not accepted leaves nothing able to write the trailer
and nothing able to put the old image back.

If ``CLOSE`` finds a block that will not take protection it stops and leaves
the gate open, so the device can still be opened and the problem looked at. A
device closed over incomplete protection could not be opened again to fix it.

Commands this firmware will not send
------------------------------------
* ``AAh`` and ``55h`` as a command, ever: on GigaDevice and Winbond parts they
  are the prefix that makes a status register write permanent.
* Anything that clears Micron Sector Protection Register bit 1, which would
  foreclose password protection for the life of the part.
* Anything that clears the gate bit on Macronix or Winbond parts while
  password mode is still off, which would freeze the protection with no
  password escape.
* ``PROVISION`` with an all-ones or all-zeros password.
