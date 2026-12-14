# Blackhole SMC GPIO interrupt latency

The record is **54 cycles minimum, 60 typical, at 800 MHz: 67.5 / 75 ns**. That's from the store
that raises a GPIO interrupt line to the first instruction of a hand-written FIRQ handler. With a
cold I-cache it is 108 cycles (135 ns). Measured on a Blackhole Galaxy (rev C), chips 0 and 17,
1024 samples per row. Chip 0 used GPIO 0 and GPIO 45; chip 17 used GPIO 0. Results matched across
chips and pins.

**How it was triggered.** Each GPIO has its own ARC interrupt line, 78 + n, equal to the pad input
XOR a bit in `EXT_INTR_ACTIVE_LOW_POLARITY_L/H` (0x8003054C / 0x80030550). Flipping that bit on a
quiet pin creates an interrupt edge without driving any pad. ARC timer 1 timestamps the trigger and
the handler; it was checked against the host clock at 800.0 MHz.

| Handler | Trigger to handler, min / typical (cycles) | ns (typical) |
|---|---|---|
| Hand-written assembly vector, FIRQ (priority 0) | **54 / 60** | **75** |
| Direct C ISR (`ISR_DIRECT_DECLARE`), FIRQ | 55 / 61 | 76 |
| Assembly or direct C ISR, regular IRQ (priority 1) | 140 / 148 | 185 |
| Stock `IRQ_CONNECT`, FIRQ | 289 / 300 | 375 |
| Stock `IRQ_CONNECT`, regular IRQ | 418 / 421 | 526 |

Where the 60 cycles go:

- **About 41 cycles (51 ns) of fabric:** the register write travels to the reset unit and the line
  shows as pending at the ARC.
- **About 30 cycles (38 ns) of core entry:** taking the interrupt and fetching the vector. Measured
  with a software-triggered interrupt (`AUX_IRQ_HINT`). The two overlap a little.
- **Not measured:** the pad input buffer and any synchronizer that sits before the polarity XOR.
  Expect a few ns more from a real board signal.

**Why everything beyond the fast path is expensive: the D-cache is disabled** (`DC_CTRL` = 0x1).
Every load from firmware RAM (CSM) costs about 15 cycles, a reset-unit register read about 19, and
a stack push is not much cheaper. So:

- A regular IRQ makes the hardware save 21 registers to the stack in uncached RAM, which costs
  50–80 cycles. The amount varied from build to build.
- Zephyr's stock wrapper adds roughly 280 cycles more, from its own stack pushes and table lookup.
- This probably slows the whole firmware, not just interrupts. It may be deliberate, because the
  host reads CSM over the NOC.

**On `firq_option`:** Zephyr already supports it, and it's on in our builds today
(`CONFIG_ARC_FIRQ=y`, one register bank). Priority 0 means FIRQ. With one register bank the
hardware saves nothing, so the handler must save what it uses:

- A GCC direct ISR already does this; this one saved only r0/r1. That makes it as fast as
  hand-written assembly.
- Zephyr's `IRQ_DIRECT_CONNECT` rejects priority 0 at build time unless there are two register
  banks; we only have one. The test works around that by writing the vector table entry at
  runtime. A real driver would need a small, deliberate bypass.
- A handler like this must not call kernel functions that can switch threads.

**For a power brake driven by board signals:**

- `irq_lock()` masks FIRQ as well. The worst case is the longest interrupt-locked section anywhere
  in the firmware.
- The ARC can latch the line on an edge ("pulse" trigger), which is what the GPIO rows used.
- The BH GPIO driver has no interrupt support yet (`-ENOTSUP`).
- GPIO 45 on chip 17 showed its line active at both polarity settings, so not every pin can be used
  this way.

The test is a 0x91 test submessage, `TT_SUB_MSG_TEST_IRQ_LATENCY`, behind
`CONFIG_TT_BH_ARC_IRQ_LATENCY_TEST` (default off), driven by
[scripts/irq_latency/irqlat.py](../scripts/irq_latency/irqlat.py).
