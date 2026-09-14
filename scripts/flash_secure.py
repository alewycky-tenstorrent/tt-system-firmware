#!/usr/bin/env python3
# Copyright (c) 2026 Tenstorrent AI ULC
# SPDX-License-Identifier: Apache-2.0

"""Manage the SPI flash hardware write protection with nothing but the driver.

tt-flash is the tool for this. This is the same four operations for a machine
that does not have it: a bring-up host, a recovery image that predates the
bundle, a CI runner, an owner who would rather not install a flashing tool on a
machine whose flash they are about to protect. It needs the tenstorrent kernel
module and firmware 19.16.0 or later, and nothing else. No pyluwen, no tt-flash,
no packages outside the standard library.

All four operations are single ARC messages, so this talks to
/dev/tenstorrent/N through one ioctl and never touches the NOC.

  status      report what each device says about its flash, and whether it
              is ready to be handed to a tenant
  open        let the firmware region be written again
  close       protect it
  provision   set the password. One-way; read the warnings
  selftest    check this script against a fake chip, with no hardware

The password is read from a file, the environment, or a prompt, never from the
command line, which every process on the machine can see. It still crosses PCIe
in the clear, so open, close and provision all want --trusted-window: no tenant
running, and the machine hard reset since the last one.

See doc/services/flash_security/index.rst.
"""

from argparse import ArgumentParser, Namespace, RawDescriptionHelpFormatter
from typing import Dict, Iterator, List, Optional, Sequence
import contextlib
import ctypes
import errno
import fcntl
import getpass
import io
import json
import os
import sys
import time

# ------------------------------------------------------------------ ioctls ---
# Mirrors tt-kmd ioctl.h. _IO(type, nr) with no size or direction bits, which
# is how every ioctl in that header is declared.

TENSTORRENT_IOCTL_MAGIC = 0xFA


def _IO(nr: int) -> int:
    return (TENSTORRENT_IOCTL_MAGIC << 8) | nr


TENSTORRENT_IOCTL_GET_DEVICE_INFO = _IO(0)
TENSTORRENT_IOCTL_SMC_MSG = _IO(17)

TENSTORRENT_SMC_MSG_POST = 1 << 0
TENSTORRENT_SMC_MSG_POLL = 1 << 1
TENSTORRENT_SMC_MSG_ABANDON = 1 << 2


class GetDeviceInfoIn(ctypes.Structure):
    _fields_ = [("output_size_bytes", ctypes.c_uint32)]


class GetDeviceInfoOut(ctypes.Structure):
    _fields_ = [
        ("output_size_bytes", ctypes.c_uint32),
        ("vendor_id", ctypes.c_uint16),
        ("device_id", ctypes.c_uint16),
        ("subsystem_vendor_id", ctypes.c_uint16),
        ("subsystem_id", ctypes.c_uint16),
        ("bus_dev_fn", ctypes.c_uint16),
        ("max_dma_buf_size_log2", ctypes.c_uint16),
        ("pci_domain", ctypes.c_uint16),
        ("reserved", ctypes.c_uint16),
    ]


class GetDeviceInfo(ctypes.Structure):
    _fields_ = [("in_", GetDeviceInfoIn), ("out", GetDeviceInfoOut)]


class SmcMsg(ctypes.Structure):
    _fields_ = [
        ("argsz", ctypes.c_uint32),
        ("flags", ctypes.c_uint32),
        ("queue_index", ctypes.c_uint32),
        ("reserved0", ctypes.c_uint32),
        ("message", ctypes.c_uint32 * 8),
    ]


PCI_DEVICE_ID_BLACKHOLE = 0xB140

# ---------------------------------------------------------------- messages ---
# include/tenstorrent/smc_msg.h

MSG_FLASH_SECURE_STATUS = 0xC8
MSG_FLASH_SECURE_OPEN = 0xC9
MSG_FLASH_SECURE_CLOSE = 0xCA
MSG_FLASH_SECURE_PROVISION = 0xCB

# include/tenstorrent/msgqueue.h. Spelled out in the request because setting a
# password cannot be undone.
FLASH_SECURE_PROVISION_MAGIC = 0x50524F56

PASSWORD_BYTES = 8

# lib/tenstorrent/bh_arc/flash_secure.c, the packed state in data[2]
STATE_PART_MASK = 0x0F
STATE_MODE_ENABLED = 1 << 4
STATE_GATE_OPEN = 1 << 5
STATE_SECURE = 1 << 6
STATE_IMG_CONFIRMED = 1 << 7
STATE_REASON_SHIFT = 8
STATE_REASON_MASK = 0x0F
STATE_PROVISIONABLE = 1 << 12

PARTS: Dict[int, str] = {
    0: "unknown",
    1: "Micron MT25Q",
    2: "Macronix MX25U",
    3: "GigaDevice GD25",
    4: "Winbond W25Q",
}

REASONS: Dict[int, str] = {
    0: "protected",
    1: "the chip is not one this firmware can protect",
    2: "the chip has no password protection",
    3: "no password has been set on this chip",
    4: "a password is set but the array is open",
    5: "the array is closed but some block below the boundary is not protected",
    6: "the chip did not answer",
}

ERRORS: Dict[int, str] = {
    1: "the chip did not answer",
    2: "the chip is not one this firmware can protect",
    3: "the password was not accepted, or is not one the firmware will set",
    4: (
        "refused: the image is unconfirmed, the part is not provisionable, or "
        "a block would not take protection"
    ),
    5: "the chip already has a password set",
    6: "the request did not carry the confirmation value",
    7: "the chip has no password set, so there is nothing to open or close",
}

TRUSTED_WINDOW_HELP = (
    "Confirm that no tenant is running on this machine and that it has been "
    "hard reset since the last one. The flash password crosses PCIe in the "
    "clear, so anything still running on the chip can read it."
)

PROVISION_HELP = (
    "Confirm that setting a password is permanent. There is no recovery from "
    "a lost password: the only repair is to replace the flash chip."
)

PASSWORD_ENV = "TT_FLASH_SECURE_PASSWORD"


class FlashSecureError(Exception):
    """Anything that stops an operation, reported without a traceback."""


# ------------------------------------------------------------------ device ---


class Device:
    """One /dev/tenstorrent/N, and the one ioctl these operations need."""

    def __init__(self, index: int) -> None:
        self.index = index
        self.path = f"/dev/tenstorrent/{index}"
        try:
            self.fd = os.open(self.path, os.O_RDWR)
        except FileNotFoundError:
            raise FlashSecureError(f"{self.path} does not exist")
        except PermissionError:
            raise FlashSecureError(
                f"no permission to open {self.path}; this needs read/write "
                f"access to the device"
            )

    def close(self) -> None:
        if self.fd >= 0:
            os.close(self.fd)
            self.fd = -1

    def __enter__(self) -> "Device":
        return self

    def __exit__(self, *exc: object) -> None:
        self.close()

    def _ioctl(self, request: int, arg: ctypes.Structure) -> None:
        fcntl.ioctl(self.fd, request, arg, True)

    def is_blackhole(self) -> bool:
        info = GetDeviceInfo()
        info.in_.output_size_bytes = ctypes.sizeof(GetDeviceInfoOut)
        try:
            self._ioctl(TENSTORRENT_IOCTL_GET_DEVICE_INFO, info)
        except OSError:
            return False
        return info.out.device_id == PCI_DEVICE_ID_BLACKHOLE

    def smc_msg(self, message: Sequence[int], timeout: float = 5.0) -> List[int]:
        """POST one ARC message and POLL until the driver has the answer."""
        post = SmcMsg()
        post.argsz = ctypes.sizeof(SmcMsg)
        post.flags = TENSTORRENT_SMC_MSG_POST
        for i, word in enumerate(message):
            post.message[i] = word
        try:
            self._ioctl(TENSTORRENT_IOCTL_SMC_MSG, post)
        except OSError as e:
            if e.errno in (errno.ENOTTY, errno.EINVAL):
                raise FlashSecureError(
                    "the driver rejected TENSTORRENT_IOCTL_SMC_MSG "
                    f"({e.strerror}); it is ioctl 17, added after driver "
                    "version 2, so this kernel module is too old"
                )
            if e.errno == errno.EOPNOTSUPP:
                raise FlashSecureError(
                    "the driver reports no usable message queue on this "
                    "device; the firmware may be too old"
                )
            raise FlashSecureError(f"the message could not be posted: {e.strerror}")

        deadline = time.monotonic() + timeout
        while True:
            poll = SmcMsg()
            poll.argsz = ctypes.sizeof(SmcMsg)
            poll.flags = TENSTORRENT_SMC_MSG_POLL
            try:
                self._ioctl(TENSTORRENT_IOCTL_SMC_MSG, poll)
                return list(poll.message)
            except OSError as e:
                if e.errno != errno.EAGAIN:
                    raise FlashSecureError(f"the message exchange failed: {e.strerror}")
            if time.monotonic() > deadline:
                self._abandon()
                raise FlashSecureError(
                    f"no answer within {timeout}s; the message was abandoned"
                )
            time.sleep(0.002)

    def _abandon(self) -> None:
        arg = SmcMsg()
        arg.argsz = ctypes.sizeof(SmcMsg)
        arg.flags = TENSTORRENT_SMC_MSG_ABANDON
        try:
            self._ioctl(TENSTORRENT_IOCTL_SMC_MSG, arg)
        except OSError:
            pass


def device_indices() -> List[int]:
    """Every /dev/tenstorrent/N present, in numeric order."""
    try:
        names = os.listdir("/dev/tenstorrent")
    except FileNotFoundError:
        return []
    return sorted(int(n) for n in names if n.isdigit())


# ----------------------------------------------------------------- the ops ---


class Status:
    """What one device reports about its flash protection."""

    def __init__(self, response: Sequence[int]) -> None:
        state = response[2]
        counts = response[3]

        # The one bit a cloud host reads before starting a client here, the
        # same one telemetry tag 83 carries. It is more than the flash: it
        # also says the chip came up correctly.
        self.cloud_ready = bool(response[4] & 1)

        self.raw_state = state
        self.jedec_id = response[1]
        self.part = state & STATE_PART_MASK
        self.reason = (state >> STATE_REASON_SHIFT) & STATE_REASON_MASK
        self.mode_enabled = bool(state & STATE_MODE_ENABLED)
        self.gate_open = bool(state & STATE_GATE_OPEN)
        self.secure = bool(state & STATE_SECURE)
        self.img_confirmed = bool(state & STATE_IMG_CONFIRMED)
        self.provisionable = bool(state & STATE_PROVISIONABLE)
        self.locked_below = counts & 0xFFFF
        self.locked_above = counts >> 16

    @property
    def part_name(self) -> str:
        return PARTS.get(self.part, "unknown")

    @property
    def summary(self) -> str:
        if self.secure:
            return "protected"
        return REASONS.get(self.reason, f"reason {self.reason}")

    def as_dict(self, index: int) -> Dict[str, object]:
        return {
            "device": index,
            "jedec_id": f"0x{self.jedec_id:06x}",
            "part": self.part_name,
            "cloud_ready": self.cloud_ready,
            "protected": self.secure,
            "state": self.summary,
            "password_set": self.mode_enabled,
            "array_open": self.gate_open,
            "image_confirmed": self.img_confirmed,
            "provisionable": self.provisionable,
            "locked_blocks_below_boundary": self.locked_below,
            "locked_blocks_above_boundary": self.locked_above,
        }


def read_status(dev: Device) -> Status:
    response = dev.smc_msg([MSG_FLASH_SECURE_STATUS, 0, 0, 0, 0, 0, 0, 0])
    code = response[0] & 0xFF
    if code != 0:
        raise FlashSecureError(
            ERRORS.get(code, f"the status message failed with {code}")
        )
    return Status(response)


def password_words(password: bytes) -> List[int]:
    """The password as the two words that follow the command code.

    struct flash_secure_password_rqst is a command byte, three bytes of
    padding, then eight bytes of password, so the first password byte lands in
    the low byte of word 1.
    """
    if len(password) != PASSWORD_BYTES:
        raise FlashSecureError(
            f"the flash password must be exactly {PASSWORD_BYTES} bytes"
        )
    return [
        int.from_bytes(password[0:4], "little"),
        int.from_bytes(password[4:8], "little"),
    ]


def send_change(dev: Device, code: int, words: List[int], what: str) -> None:
    message = [code] + words
    message += [0] * (8 - len(message))
    response = dev.smc_msg(message)
    status = response[0] & 0xFF
    if status != 0:
        raise FlashSecureError(
            f"could not {what} the flash: {ERRORS.get(status, f'error {status}')}"
        )


def parse_password(text: str) -> bytes:
    """A password written as hex digits, with or without separators."""
    cleaned = text.replace(" ", "").replace("-", "").replace(":", "")
    if cleaned.lower().startswith("0x"):
        cleaned = cleaned[2:]

    if len(cleaned) != PASSWORD_BYTES * 2:
        raise FlashSecureError(
            f"the flash password is {PASSWORD_BYTES * 2} hex digits "
            f"({PASSWORD_BYTES} bytes); got {len(cleaned)}"
        )

    try:
        password = bytes.fromhex(cleaned)
    except ValueError:
        raise FlashSecureError("the flash password has to be hex digits")

    if password in (b"\xff" * PASSWORD_BYTES, b"\x00" * PASSWORD_BYTES):
        raise FlashSecureError(
            "that password is what an unset part already holds, so it would "
            "be guessed first; pick another"
        )

    return password


def read_password(args: Namespace) -> bytes:
    """From a file, the environment, or a prompt. Never from argv."""
    if args.password_file is not None:
        with open(args.password_file) as f:
            text = f.read().strip()
    elif PASSWORD_ENV in os.environ:
        text = os.environ[PASSWORD_ENV].strip()
    else:
        text = getpass.getpass("Flash password (16 hex digits): ").strip()

    return parse_password(text)


def selected_devices(args: Namespace) -> List[int]:
    indices = args.devices or device_indices()
    if not indices:
        raise FlashSecureError("no /dev/tenstorrent devices found")
    return indices


def require_trusted_window(args: Namespace) -> None:
    if not args.trusted_window:
        raise FlashSecureError(
            "refusing to send a flash password without --trusted-window.\n  "
            + TRUSTED_WINDOW_HELP
        )


# --------------------------------------------------------------- commands ---


def cmd_status(args: Namespace) -> int:
    rows: List[Dict[str, object]] = []
    failures = 0

    for index in selected_devices(args):
        try:
            with Device(index) as dev:
                if not dev.is_blackhole():
                    continue
                rows.append(read_status(dev).as_dict(index))
        except FlashSecureError as e:
            failures += 1
            if args.json:
                rows.append({"device": index, "error": str(e)})
            else:
                print(f"Device {index}: {e}", file=sys.stderr)

    if args.json:
        print(json.dumps(rows, indent=2))
    else:
        for row in rows:
            if "error" in row:
                continue
            print(
                f"Device {row['device']}: {row['part']} ({row['jedec_id']}) "
                f"{row['state']}"
            )
            print(f"\tready for a tenant: {'yes' if row['cloud_ready'] else 'NO'}")
            print(
                f"\tpassword set: {row['password_set']}, "
                f"array open: {row['array_open']}, "
                f"image confirmed: {row['image_confirmed']}"
            )
            print(
                f"\tprotected blocks: {row['locked_blocks_below_boundary']} below "
                f"the boundary, {row['locked_blocks_above_boundary']} above it"
            )
            if not row["provisionable"]:
                print(
                    "\tthis firmware will report protection on this part but "
                    "will not set it"
                )

    return 1 if failures else 0


def cmd_open(args: Namespace) -> int:
    require_trusted_window(args)
    password = read_password(args)
    words = password_words(password)
    failures = 0

    for index in selected_devices(args):
        try:
            with Device(index) as dev:
                if not dev.is_blackhole():
                    continue
                send_change(dev, MSG_FLASH_SECURE_OPEN, words, "open")
                print(f"Device {index}: flash open")
        except FlashSecureError as e:
            failures += 1
            print(f"Device {index}: {e}", file=sys.stderr)

    return 1 if failures else 0


def cmd_close(args: Namespace) -> int:
    require_trusted_window(args)
    password = read_password(args)
    words = password_words(password)
    failures = 0

    for index in selected_devices(args):
        try:
            with Device(index) as dev:
                if not dev.is_blackhole():
                    continue

                status = read_status(dev)
                if not status.img_confirmed:
                    raise FlashSecureError(
                        "the running image has not been confirmed to the "
                        "bootloader, so closing would leave nothing able to "
                        "put the old one back; reset the board and try again"
                    )

                send_change(dev, MSG_FLASH_SECURE_CLOSE, words, "close")
                print(f"Device {index}: flash protected")
        except FlashSecureError as e:
            failures += 1
            print(f"Device {index}: {e}", file=sys.stderr)

    return 1 if failures else 0


def cmd_provision(args: Namespace) -> int:
    require_trusted_window(args)

    if not args.yes_provision_is_permanent:
        raise FlashSecureError(
            "refusing to set a flash password without "
            "--yes-provision-is-permanent.\n  " + PROVISION_HELP
        )

    password = read_password(args)
    words = password_words(password) + [FLASH_SECURE_PROVISION_MAGIC]
    failures = 0

    for index in selected_devices(args):
        try:
            with Device(index) as dev:
                if not dev.is_blackhole():
                    continue
                send_change(dev, MSG_FLASH_SECURE_PROVISION, words, "provision")
                print(f"Device {index}: password set, flash protected")
        except FlashSecureError as e:
            failures += 1
            print(f"Device {index}: {e}", file=sys.stderr)

    print("Keep that password. There is no recovery from losing it.")

    return 1 if failures else 0


# ---------------------------------------------------------------- selftest ---


class _FakeDevice:
    """A chip that answers the four messages, for the selftest.

    It checks the request the way the firmware does rather than accepting
    anything, so an encoding mistake here shows up as a refusal.
    """

    provisioned_password = bytes([1, 2, 3, 4, 5, 6, 7, 8])

    def __init__(self, index: int) -> None:
        self.index = index
        self.sent: List[List[int]] = []
        self.gate_open = False
        self.mode_enabled = True
        self.locked_below = 192

    def __enter__(self) -> "_FakeDevice":
        return self

    def __exit__(self, *exc: object) -> None:
        pass

    def close(self) -> None:
        pass

    def is_blackhole(self) -> bool:
        return True

    def _password(self, message: Sequence[int]) -> bytes:
        return message[1].to_bytes(4, "little") + message[2].to_bytes(4, "little")

    def _state(self) -> int:
        secure = self.mode_enabled and not self.gate_open and self.locked_below == 192
        reason = 0 if secure else (4 if self.gate_open else 3)
        return (
            1
            | (STATE_MODE_ENABLED if self.mode_enabled else 0)
            | (STATE_GATE_OPEN if self.gate_open else 0)
            | (STATE_SECURE if secure else 0)
            | STATE_IMG_CONFIRMED
            | (reason << STATE_REASON_SHIFT)
        )

    def smc_msg(self, message: Sequence[int], timeout: float = 5.0) -> List[int]:
        self.sent.append(list(message))
        code = message[0] & 0xFF

        if code == MSG_FLASH_SECURE_STATUS:
            state = self._state()
            ready = 1 if state & STATE_SECURE else 0
            return [0, 0x20BB20, state, self.locked_below, ready, 0, 0, 0]

        if code in (MSG_FLASH_SECURE_OPEN, MSG_FLASH_SECURE_CLOSE):
            if self._password(message) != self.provisioned_password:
                return [3, 0, self._state(), 0, 0, 0, 0, 0]
            self.gate_open = code == MSG_FLASH_SECURE_OPEN
            self.locked_below = 0 if self.gate_open else 192
            return [0, 0, self._state(), 0, 0, 0, 0, 0]

        if code == MSG_FLASH_SECURE_PROVISION:
            if message[3] != FLASH_SECURE_PROVISION_MAGIC:
                return [6, 0, self._state(), 0, 0, 0, 0, 0]
            return [5, 0, self._state(), 0, 0, 0, 0, 0]

        raise AssertionError(f"unexpected message 0x{code:02x}")


@contextlib.contextmanager
def _muted() -> Iterator[None]:
    """Swallow what a command prints; the selftest reports its own result."""
    sink = io.StringIO()
    with contextlib.redirect_stdout(sink), contextlib.redirect_stderr(sink):
        yield


def cmd_selftest(args: Namespace) -> int:
    """Check the encoding and the refusals without a device."""
    checks = 0

    def check(condition: bool, what: str) -> None:
        nonlocal checks
        if not condition:
            raise FlashSecureError(f"selftest: {what}")
        checks += 1

    # A password is eight bytes of hex, however it was punctuated, and the two
    # values an unset part already holds are not one.
    expected = bytes([0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77])
    for text in (
        "0011223344556677",
        "0x0011223344556677",
        "00:11:22:33:44:55:66:77",
        "0011-2233-4455-6677",
    ):
        check(parse_password(text) == expected, f"{text} should parse")
    for text in ("ff" * 8, "00" * 8, "0011", "zz" * 8):
        try:
            parse_password(text)
            raise FlashSecureError(f"selftest: {text} should be refused")
        except FlashSecureError as e:
            check("selftest" not in str(e), f"{text} should be refused")

    # The password lands where struct flash_secure_password_rqst puts it.
    check(
        password_words(expected) == [0x33221100, 0x77665544],
        "the password should be packed little endian after the command word",
    )

    # The reply decodes the way flash_secure.c packs it.
    protected = Status(
        [0, 0x20BB20, 1 | STATE_MODE_ENABLED | STATE_SECURE, 192, 0, 0, 0, 0]
    )
    check(protected.secure and protected.summary == "protected", "a protected reply")
    check(protected.part_name == "Micron MT25Q", "the part name")
    check(protected.locked_below == 192, "the count below the boundary")
    counts = Status([0, 0, 4 | (5 << STATE_REASON_SHIFT), 191 | (2 << 16), 0, 0, 0, 0])
    check(counts.locked_above == 2, "the count above the boundary")
    check(not counts.secure and "not protected" in counts.summary, "a hole is reported")

    # Neither a password nor a provision goes out without being asked for.
    for argv, expect in (
        (["open"], "--trusted-window"),
        (["close"], "--trusted-window"),
        (["provision", "--trusted-window"], "--yes-provision-is-permanent"),
    ):
        try:
            with _muted():
                COMMANDS[argv[0]](parse_args(argv))
            raise FlashSecureError(f"selftest: {argv} should be refused")
        except FlashSecureError as e:
            check(expect in str(e), f"{argv} should name {expect}")

    # And the whole round trip, against a chip that checks what it is sent.
    fake = _FakeDevice(0)
    saved_device, saved_indices = globals()["Device"], globals()["device_indices"]
    globals()["Device"] = lambda index: fake
    globals()["device_indices"] = lambda: [0]
    try:
        with _muted():
            check(read_status(fake).secure, "the fake starts protected")
            check(read_status(fake).cloud_ready, "and reports itself ready")

            opened = Namespace(
                devices=[0], password_file=None, trusted_window=True, json=False
            )
            os.environ[PASSWORD_ENV] = _FakeDevice.provisioned_password.hex()
            check(cmd_open(opened) == 0, "open with the right password")
            check(fake.gate_open, "open should open the gate")
            check(not read_status(fake).secure, "an open array is not protected")
            check(
                not read_status(fake).cloud_ready,
                "and a chip with an open array is not ready",
            )

            check(cmd_close(opened) == 0, "close with the right password")
            check(
                not fake.gate_open and read_status(fake).secure,
                "close protects again",
            )

            os.environ[PASSWORD_ENV] = "99" * 8
            check(cmd_open(opened) != 0, "open with the wrong password should fail")

            provision = Namespace(
                devices=[0],
                password_file=None,
                trusted_window=True,
                yes_provision_is_permanent=True,
            )
            check(
                cmd_provision(provision) != 0,
                "provisioning a part that already has a password should fail",
            )
            check(
                fake.sent[-1][3] == FLASH_SECURE_PROVISION_MAGIC,
                "the provision request should carry the magic",
            )
    finally:
        globals()["Device"], globals()["device_indices"] = saved_device, saved_indices
        os.environ.pop(PASSWORD_ENV, None)

    print(f"selftest: {checks} checks passed")
    return 0


COMMANDS = {
    "status": cmd_status,
    "open": cmd_open,
    "close": cmd_close,
    "provision": cmd_provision,
    "selftest": cmd_selftest,
}


def parse_args(argv: Optional[List[str]]) -> Namespace:
    parser = ArgumentParser(
        description=__doc__, formatter_class=RawDescriptionHelpFormatter
    )
    actions = parser.add_subparsers(title="action", dest="action", required=True)

    def common(sub: ArgumentParser, password: bool = True) -> None:
        sub.add_argument(
            "-d",
            "--device",
            action="append",
            type=int,
            dest="devices",
            metavar="N",
            help="only this device; may be given more than once. "
            "Default: every Blackhole device",
        )
        if password:
            sub.add_argument(
                "--password-file",
                metavar="PATH",
                help=f"read the password from this file. Otherwise "
                f"${PASSWORD_ENV}, otherwise a prompt. Never taken from the "
                f"command line, which every process on the machine can see",
            )
            sub.add_argument(
                "--trusted-window", action="store_true", help=TRUSTED_WINDOW_HELP
            )

    status = actions.add_parser("status", help="report the protection state")
    common(status, password=False)
    status.add_argument("--json", action="store_true", help="report as JSON")

    common(actions.add_parser("open", help="open the flash array for writing"))
    common(actions.add_parser("close", help="protect the flash array"))

    provision = actions.add_parser(
        "provision", help="set the flash password. Permanent"
    )
    common(provision)
    provision.add_argument(
        "--yes-provision-is-permanent", action="store_true", help=PROVISION_HELP
    )

    actions.add_parser(
        "selftest",
        help="check the message encoding and the refusals; needs no hardware",
    )

    return parser.parse_args(argv)


def main(argv: Optional[List[str]] = None) -> int:
    args = parse_args(argv)
    try:
        return COMMANDS[args.action](args)
    except FlashSecureError as e:
        print(f"Error: {e}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        return 130


if __name__ == "__main__":
    sys.exit(main())
