"""Check locally managed application images after a PlatformIO build."""

import os
import sys
from pathlib import Path


def check(image: Path) -> None:
    data = image.read_bytes()
    # Require a recognizable application image so a missing or empty artifact cannot pass.
    for required in (b"/api/display", b"/api/setup"):
        if required not in data:
            raise SystemExit(f"{image} lacks {required!r}. Check the build and artifact path.")
    for forbidden in (b"/api/log", b"Log-Level", b"panel_power_ms=", b"Cleared %d stored logs"):
        if forbidden in data:
            raise SystemExit(f"{image} still contains {forbidden!r}")
    print(f"{image} passed")


if __name__ == "__main__":
    profiles = sys.argv[1:] or (
        "trmnl_local", "trmnl_4clr_local", "TRMNL_X_local", "TRMNL_X_local_partial", "TRMNL_X_local_verified",
    )
    build = Path(os.environ.get("PLATFORMIO_BUILD_DIR", ".pio/build"))
    for profile in profiles:
        check(build / profile / "firmware.bin")
