"""Compare identical FLOAT inputs with the FLOAT and Supervised policies."""
import pathlib
import subprocess
import sys
import tempfile
root = pathlib.Path(tempfile.mkdtemp(prefix="raven-p34-trace-"))
base, new = root / "float.trace", root / "supervised.trace"
subprocess.run([sys.argv[1], "--trace-scenarios", str(base)], check=True, capture_output=True)
subprocess.run([sys.argv[1], "--trace-supervised", str(new)], check=True, capture_output=True)
a, b = base.read_bytes(), new.read_bytes()
if a != b:
    al, bl = a.splitlines(), b.splitlines()
    first = next((i for i, pair in enumerate(zip(al, bl)) if pair[0] != pair[1]), min(len(al), len(bl)))
    raise AssertionError(f"P34-A1 wire/state mismatch at line {first+1}; artifacts={root}")
print(f"P34-A1 PASS: {len(a)} identical bytes, artifacts={root}")
