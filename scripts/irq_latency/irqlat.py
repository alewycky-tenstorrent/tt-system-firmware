#!/usr/bin/env python3
"""Drive TT_SUB_MSG_TEST_IRQ_LATENCY on a Blackhole SMC and print latency stats."""

import argparse
import time

import pyluwen

TT_SMC_MSG_TEST_CMD = 0x91
TT_SUB_MSG_TEST_IRQ_LATENCY = 0x2

MODE_PROBE, MODE_POLL, MODE_GPIO, MODE_HINT, MODE_CLOCK, MODE_APB = range(6)
VARIANTS = {
    0: "Zephyr IRQ_CONNECT, RIRQ (prio 1)",
    1: "Zephyr IRQ_CONNECT, FIRQ (prio 0)",
    2: "IRQ_DIRECT_CONNECT C, RIRQ",
    5: "IRQ_DIRECT_CONNECT C, FIRQ",
    3: "raw asm vector, RIRQ",
    4: "raw asm vector, FIRQ",
}
FLAG_COLD_ICACHE = 1


def cmd(chip, mode: int, variant: int = 0, flags: int = 0, gpio: int = 0, iters: int = 0) -> list[int]:
    req = [
        TT_SMC_MSG_TEST_CMD | TT_SUB_MSG_TEST_IRQ_LATENCY << 8,
        mode | variant << 8 | flags << 16 | gpio << 24,
        iters,
    ]
    req += [0] * (8 - len(req))
    rsp = chip.as_bh().arc_msg_buf(req)
    status = rsp[0] & 0xFF
    if status != 0:
        raise RuntimeError(f"mode {mode} variant {variant} gpio {gpio}: status {status}")
    return rsp


def calibrate(chip, secs: float) -> float:
    r0 = cmd(chip, MODE_CLOCK)
    h0 = time.monotonic()
    time.sleep(secs)
    r1 = cmd(chip, MODE_CLOCK)
    h1 = time.monotonic()
    t1 = (r1[1] - r0[1]) & 0xFFFFFFFF
    k = (r1[2] - r0[2]) & 0xFFFFFFFF
    mhz = t1 / (h1 - h0) / 1e6
    print(f"timer1 {mhz:.1f} MHz (k_cycle {k / (h1 - h0) / 1e6:.1f} MHz) over {h1 - h0:.2f}s")
    return mhz


def probe(chip) -> list[int]:
    stable = []
    for g in range(64):
        r = cmd(chip, MODE_PROBE, gpio=g)
        a, b = r[1], r[2]
        ok = (a, b) in ((0, 1000), (1000, 0))
        if ok:
            stable.append(g)
        else:
            print(f"  gpio {g:2d}: asserted {a}/1000 at pol, {b}/1000 at ~pol")
    print(f"stable lines: {stable}")
    print(f"pol L/H after probe: {r[3]:#010x} {r[4]:#010x}")
    return stable


def fmt(rsp: list[int], mhz: float) -> str:
    n, mn, p50, p90, p99, mx = rsp[1:7]
    to, sp = rsp[7] & 0xFFFF, rsp[7] >> 16
    ns = lambda c: c * 1000 / mhz
    s = (f"n={n:4d}  min {mn:5d} ({ns(mn):7.1f} ns)  p50 {p50:5d} ({ns(p50):7.1f} ns)  "
         f"p90 {p90:5d}  p99 {p99:5d}  max {mx:6d} ({ns(mx):8.1f} ns)")
    if to or sp:
        s += f"  timeouts {to} spurious {sp}"
    return s


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--chip", type=int, default=0)
    ap.add_argument("--gpio", type=int, default=None)
    ap.add_argument("--iters", type=int, default=1024)
    ap.add_argument("--no-probe", action="store_true")
    args = ap.parse_args()

    chip = pyluwen.detect_chips()[args.chip]
    mhz = calibrate(chip, 2.0)

    gpio = args.gpio
    if not args.no_probe:
        stable = probe(chip)
        if gpio is None:
            gpio = stable[0]
    print(f"using gpio {gpio} (ARC IRQ {78 + gpio})")

    print(f"{'APB write+readback':40s} {fmt(cmd(chip, MODE_APB, gpio=gpio, iters=args.iters), mhz)}")
    print(f"{'polarity write -> IRQ_PENDING':40s} {fmt(cmd(chip, MODE_POLL, gpio=gpio, iters=args.iters), mhz)}")
    for label, mode, flags in (("HINT", MODE_HINT, 0), ("GPIO", MODE_GPIO, 0),
                               ("GPIO cold I$", MODE_GPIO, FLAG_COLD_ICACHE)):
        print(f"--- {label}")
        for v, name in VARIANTS.items():
            r = cmd(chip, mode, variant=v, flags=flags, gpio=gpio, iters=args.iters)
            print(f"{name:40s} {fmt(r, mhz)}")


if __name__ == "__main__":
    main()
