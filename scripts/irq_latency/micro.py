import sys
sys.path.insert(0, str(__import__("pathlib").Path(__file__).parent))
import pyluwen
from irqlat import cmd, fmt, MODE_APB, MODE_POLL
MODE_MICRO = 6

NAMES = ["empty", "lr AUX_IRQ_ACT", "lr ICAUSE", "lr AUX_IRQ_HINT", "lr IRQ_PENDING",
         "clri+seti", "ld cached word", "push+pop r58", "lr COUNT1", "ld reset-unit reg"]
chip = pyluwen.detect_chips()[0]
base = None
for v, n in enumerate(NAMES):
    r = cmd(chip, MODE_MICRO, variant=v, iters=512)
    if v == 0:
        base = r[2]
    print(f"{n:20s} min {r[2]:4d} p50 {r[3]:4d} max {r[6]:5d}  -> {(r[2] - base) / 8:6.1f} cyc/op")
print(f"{'APB write+readback':20s} {fmt(cmd(chip, MODE_APB, gpio=0, iters=1024), 800)}")
print(f"{'write -> IRQ_PENDING':20s} {fmt(cmd(chip, MODE_POLL, gpio=0, iters=1024), 800)}")
