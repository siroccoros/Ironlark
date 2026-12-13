"""Check that replaying a recorded flight keeps every timestamp, transform, and payload byte-identical.

Runs natively on the host on a run folder holding a native Zstd bag (./ironlark check --record):

    ./ironlark check-replay runs/<run>

Plays bag/recording.ilbag over a fresh lock-free /dev/shm ring buffer while ilbag records what it
publishes to replay/recording.ilbag, then compares SHA-256 digests of every message across all
topics in order. Writes replay_check.json beside the bag; exits nonzero on any difference.
"""

import json
import os
import shutil
import struct
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
TOPICS = [
    "/clock",
    "/imu/data",
    "/lidar/points",
    "/camera/image_raw",
    "/camera/camera_info",
    "/tf_static",
    "/ground_truth/pose",
    "/ground_truth/velocity",
]


def _parse_digests(raw):
    out = {}
    mv = memoryview(raw)
    off = 0
    for topic in TOPICS:
        (count,) = struct.unpack_from("<I", mv, off)
        off += 4
        nbytes = count * 32
        chunk = raw[off : off + nbytes]
        off += nbytes
        out[topic] = [chunk[i : i + 32] for i in range(0, nbytes, 32)]
    return out


def digests(bag):
    """Per topic: a SHA-256 digest of each recorded message (timestamp + payload) in order."""
    ilbag = ROOT / "tools/ilbag"
    raw = subprocess.check_output([str(ilbag), "digests", str(bag)])
    return _parse_digests(raw)


def compare(original, replayed):
    """Per topic, whether the replay holds the original's messages in order; a topic either bag
    lacks fails."""
    report = {"topics": {}}
    for topic in TOPICS:
        a, b = original.get(topic, []), replayed.get(topic, [])
        entry = {"recorded": len(a), "replayed": len(b), "equal": bool(a) and a == b}
        if a != b:
            entry["first_difference"] = next((i for i, (x, y) in enumerate(zip(a, b)) if x != y), min(len(a), len(b)))
        report["topics"][topic] = entry
    report["passed"] = all(entry["equal"] for entry in report["topics"].values())
    return report


def main():
    run = Path(sys.argv[1])
    replay = run / "replay"
    shutil.rmtree(replay, ignore_errors=True)
    ilbag = str(ROOT / "tools/ilbag")
    shm_name = f"/ironlark-replay-check-{os.getpid()}"

    recorder = subprocess.Popen([ilbag, "record", shm_name, str(replay)])
    try:
        subprocess.run([ilbag, "play", str(run / "bag"), "--shm", shm_name, "--wait-readers", "1"], check=True)
        recorder.wait(timeout=30)
        if recorder.returncode != 0:
            raise RuntimeError(f"ilbag record exited with code {recorder.returncode}")
    finally:
        if recorder.poll() is None:
            recorder.terminate()
            recorder.wait(timeout=5)

    # Hash both bags in parallel on separate cores in native C++.
    p_orig = subprocess.Popen([ilbag, "digests", str(run / "bag")], stdout=subprocess.PIPE)
    p_rep = subprocess.Popen([ilbag, "digests", str(replay)], stdout=subprocess.PIPE)
    raw_orig, _ = p_orig.communicate()
    raw_rep, _ = p_rep.communicate()
    if p_orig.returncode != 0 or p_rep.returncode != 0:
        raise RuntimeError(f"ilbag digests failed (orig={p_orig.returncode}, replay={p_rep.returncode})")

    report = compare(_parse_digests(raw_orig), _parse_digests(raw_rep))
    (run / "replay_check.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report, indent=2))
    sys.exit(0 if report["passed"] else 1)


if __name__ == "__main__":
    main()
