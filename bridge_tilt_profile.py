"""Profile the remote AP signal at measured pitch positions."""

import argparse
from datetime import datetime
import ipaddress
import json
from statistics import median
import time

from bridge_alignment import ROOT, STATION_MAC, move_in_window, open_radio, stable_pose, write_json
from gimbal_control import Gimbal


def profile(gimbal, radio, span, path, limits):
    initial = stable_pose(gimbal, limits, wait=3)
    center = initial[2]
    original_goal = gimbal.word(2, 42)
    targets = [center + delta for delta in (-span, -(span // 2), 0, span // 2, span)]
    lo, hi = limits[2]
    if min(*targets, original_goal) < lo + 6 or max(*targets, original_goal) > hi - 6:
        raise ValueError("Pitch targets exceed the configured test window")
    radio.sample()
    data = dict(initial=initial, original_goal=original_goal, points=[])
    write_json(path, data)

    def measure(stage, target, move=True):
        before = stable_pose(gimbal, limits, wait=3)
        reached = None
        if move:
            try:
                move_in_window(gimbal, limits, 2, target, timeout=2.5, tolerance=6)
                reached = True
            except TimeoutError:
                gimbal.stop(2)  # Only sample a missed target after a confirmed hold.
                reached = False
        time.sleep(1)
        pose = stable_pose(gimbal, limits, wait=3)
        samples = []
        for i in range(4):
            sample = radio.sample()
            after = stable_pose(gimbal, limits)
            if abs(after[1] - initial[1]) > 3 or abs(after[2] - pose[2]) > 2:
                raise RuntimeError("Axis drifted during signal measurement")
            samples.append(sample)
            if i < 3:
                time.sleep(.6)
        point = dict(stage=stage, goal=target, feedback=pose[2],
                     direction=(target > before[2]) - (target < before[2]) if move else None,
                     reached=reached, error_steps=pose[2] - target if move else None,
                     relative_encoder_deg=(pose[2] - center) * 360 / 4096,
                     ap_median_dbm=median(s["ap_rx_dbm"] for s in samples),
                     station_median_dbm=median(s["station_rx_dbm"] for s in samples),
                     score_dbm=median(min(s["ap_rx_dbm"], s["station_rx_dbm"]) for s in samples),
                     samples=samples)
        data["points"].append(point)
        write_json(path, data)
        print(json.dumps({k: v for k, v in point.items() if k != "samples"}), flush=True)
        return point

    baseline = measure("baseline", center, move=False)
    points = [measure("scan", target) for target in targets]
    winner = max([baseline, *points],
                 key=lambda p: (p["score_dbm"], -abs(p["feedback"] - center)))
    left = [p for p in points if p["feedback"] <= winner["feedback"] - 11]
    right = [p for p in points if p["feedback"] >= winner["feedback"] + 11]
    held, reason = None, "peak did not show at least 2 dB falloff on both sides"
    if left and right and all(
        winner["score_dbm"] - side["score_dbm"] >= 2
        for side in (min(left, key=lambda p: abs(p["feedback"] - winner["feedback"])),
                     min(right, key=lambda p: abs(p["feedback"] - winner["feedback"])))
    ):
        # Revisit from the lower side, as in the main sweep.
        measure("reapproach", min(left, key=lambda p: p["feedback"])["goal"])
        confirm = measure("candidate_repeat", winner["goal"])
        if (abs(confirm["feedback"] - winner["feedback"]) <= 6
                and confirm["score_dbm"] >= winner["score_dbm"] - 1
                and confirm["score_dbm"] >= baseline["score_dbm"] + 2):
            held, reason = confirm, "pitch peak confirmed"
        else:
            reason = "candidate did not repeat or improve the baseline by 2 dB"
    if held is None:
        held = measure("return", original_goal)
    data["result"] = dict(reason=reason, candidate_feedback=winner["feedback"],
                          final_feedback=held["feedback"], final_score_dbm=held["score_dbm"],
                          returned_near_start=abs(held["feedback"] - center) <= 6)
    write_json(path, data)
    print(json.dumps(data["result"]), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ap", type=ipaddress.IPv4Address, default="192.168.1.103")
    parser.add_argument("--port", default="COM4")
    parser.add_argument("--span", type=int, default=46, choices=range(23, 69), metavar="STEPS")
    parser.add_argument("--pitch-min", type=int, required=True)
    parser.add_argument("--pitch-max", type=int, required=True)
    parser.add_argument("--execute", action="store_true")
    args = parser.parse_args()
    if not args.execute:
        parser.error("Live motion requires --execute and confirmed mounted pitch bounds")
    args.web, args.user, args.fingerprint, args.station_mac = True, None, "", STATION_MAC
    radio = open_radio(args)
    out = ROOT / "logs" / "alignment"
    out.mkdir(parents=True, exist_ok=True)
    path = out / f"{datetime.now():%Y%m%d-%H%M%S-%f}-pitch-profile.json"
    with Gimbal(args.port) as gimbal:
        configs = {sid: gimbal.config(sid) for sid in (1, 2)}
        if not configs[2]["minimum"] <= args.pitch_min < args.pitch_max <= configs[2]["maximum"]:
            raise ValueError("Pitch window must stay within the hardware limits")
        limits = {1: (configs[1]["minimum"], configs[1]["maximum"]),
                  2: (args.pitch_min, args.pitch_max)}
        print(path, flush=True)
        profile(gimbal, radio, args.span, path, limits)


if __name__ == "__main__":
    try:
        main()
    except (Exception, KeyboardInterrupt) as error:
        raise SystemExit(f"Pitch profile stopped: {error or type(error).__name__}")
