#!/usr/bin/env python3
"""Interleaved 6-ball burst A/B on the intake FEED power (SystemConstants.Intake.SHOOT_FEED_POWER since the burst
feeds in FEED mode - INTAKE_FEED_POWER for the first run, 2026-12-04 - set live
through FTC Dashboard before each burst), PIDF fixed. Reuses bursts_ab.one() for the burst + scoring.
usage: TARGET=1200 OUT=... python3 feed_ab.py '{"f10": 1.0, "f06": 0.6}' N tag"""
import json, os, random, sys, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "swervetune"))
import bursts_ab, ftcdash

PIDF = os.environ.get("PIDF", "450 0.1 0 14.0")


def set_feed(p):
    with ftcdash.Dash() as c:
        c.send({"type": "SAVE_CONFIG", "configDiff": {"__type": "custom", "__value": {"Intake": {
            "__type": "custom", "__value": {os.environ.get("FEED_KEY", "SHOOT_FEED_POWER"): {"__type": "double", "__value": float(p)}}}}}})
        time.sleep(0.5)


def main():
    arms = json.loads(sys.argv[1]); n = int(sys.argv[2]); tag = sys.argv[3]
    order = []
    for _ in range(n):
        blk = list(arms); random.shuffle(blk); order += blk
    print("order:", order, flush=True)
    try:
        for i, a in enumerate(order):
            set_feed(arms[a])
            bursts_ab.one(f"{tag}-{i+1:02d}-{a}", PIDF)
    finally:
        r = float(os.environ.get("RESTORE", "0.6"))
        set_feed(r)
        print("feed power restored to", r, flush=True)


if __name__ == "__main__":
    main()
