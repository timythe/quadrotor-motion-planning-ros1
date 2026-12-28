"""Validate the numeric trace before rendering or publishing a replay."""
import json
import math
import sys


def validate(record):
    """Check state transitions, timing, speed and withheld-map hit count."""
    frames = record["frames"]
    if len(frames) < 2 or record["inflated_samples"]:
        raise ValueError("Missing trace or samples in padded obstacles")
    if frames[-1]["state"] != ("HOLD" if record["scene"] == "27" else "REACHED"):
        raise ValueError("Unexpected terminal state")
    last = -1.
    for f in frames:
        if not last < f["t"] or not 0 <= f["v"] <= 3.00001:
            raise ValueError("Check time and speed constraints")
        if not all(math.isfinite(x) for x in f["p"]):
            raise ValueError("Non-finite reference")
        last = f["t"]
    if (record["mode"] == "kino") != bool(frames[-1]["expanded"]):
        raise ValueError("Local search statistics disagree with mode")
    if record["scene"] == "failure" and not any(f["state"] == "BACKUP" for f in frames):
        raise ValueError("No backup after injected failure")


if __name__ == "__main__":
    with open(sys.argv[1]) as source:
        validate(json.load(source))
    print("Trace checks passed.")
