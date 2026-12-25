"""Build the one-wheel bench test for a Raspberry Pi Pico (product/rover/BENCH_ONE_WHEEL.md).

    python firmware/tools/build_one_wheel.py [build_dir]
Needs what build_drive_board.py needs, plus the pico-sdk's TinyUSB for the USB console, fetched once with:
    git -C <pico-sdk> submodule update --init --depth 1 lib/tinyusb
Writes <build_dir>/one_wheel.uf2 (default firmware/.pio/one_wheel).
"""
import sys
from pathlib import Path

import build_drive_board as b


def main() -> int:
    if not (b.SDK / "lib" / "tinyusb" / "src" / "tusb.h").exists():
        sys.exit(f"TinyUSB is missing: git -C {b.SDK} submodule update --init --depth 1 lib/tinyusb")
    b.build(b.HERE.parent / "one_wheel", "one_wheel",
            Path(sys.argv[1]) if len(sys.argv) > 1 else b.HERE.parent / ".pio" / "one_wheel")
    return 0


if __name__ == "__main__":
    sys.exit(main())
