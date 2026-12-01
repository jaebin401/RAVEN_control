"""Compare simulated P2 behavior with the reviewed P2 reference trace."""

import hashlib
import os
from pathlib import Path
import subprocess
import sys
import tempfile

# 30 scripted scenarios and seeds 5378338 through 5378345.
# R-17 changes only E8's support-recovery blockage scenario in this trace.
BASELINE_SHA256 = "fd655fb753f24555206a712c875793fcbdcdaadab3294c9b5f740285e33ffc6a"


def main():
    with tempfile.TemporaryDirectory(prefix="raven-p2-trace-") as work:
        trace = Path(work) / "after.trace"
        subprocess.run(
            [sys.argv[1], "--trace", str(trace)],
            env={**os.environ, "TMPDIR": work},
            check=True,
            timeout=25,
        )
        data = trace.read_bytes()
        if len(sys.argv) == 3 and data != Path(sys.argv[2]).read_bytes():
            raise SystemExit("P2-A1: trace differs from the supplied reference trace")
        actual = hashlib.sha256(data).hexdigest()
        if actual != BASELINE_SHA256:
            raise SystemExit(f"P2-A1: trace differs ({actual}, expected {BASELINE_SHA256})")
        print(f"P2-A1 PASS: exact trace SHA-256 {actual}")


if __name__ == "__main__":
    main()
