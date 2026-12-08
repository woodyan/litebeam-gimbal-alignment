"""Attended RF search across one servo axis's configured travel."""

import argparse
from datetime import datetime
import ipaddress
import json
from pathlib import Path
from statistics import median
import time

from bridge_alignment import (
    ROOT, STATION_MAC, PeerNotAssociated, PeerTelemetryPending, PoseNotStationary,
    move_in_window, open_radio, scan_targets, stable_pose, write_json,
)
from gimbal_control import Gimbal


def sweep(gimbal, radio, path, limits, axis=1, acquire=False, acquire_step=46,
          direct_management=False, center=None, identity=None, resume=False):
    current_pose = stable_pose(gimbal, limits, wait=3)
    coordinate = "pan" if axis == 1 else "tilt"
    other = "tilt" if axis == 1 else "pan"
    low, high = limits[axis]
    margin = 8 if axis == 1 else 28
    ends = low + margin, high - margin
    if ends[0] >= ends[1]:
        raise ValueError("Configured travel is too narrow for an end-to-end sweep")
    targets = [round(ends[0] + (ends[1] - ends[0]) * i / 4) for i in range(5)]
    identity = dict(identity or {})
    config = dict(axis=axis, limits={str(k): list(v) for k, v in limits.items()},
                  acquire_step=acquire_step, direct_management=direct_management, identity=identity)
    if resume:
        report = json.loads(path.read_text(encoding="utf-8"))
        if report.get("version") != 2 or report.get("config") != config or "result" in report:
            raise ValueError("Resume requires an unfinished compatible log from the same setup")
        initial = {int(k): v for k, v in report["initial"].items()}
        pending = report.get("pending")
        last = report["points"][-1] if report["points"] else None
        if pending:
            origin, target = pending["from"], pending["target"]
            if (not min(origin, target)-6 <= current_pose[axis] <= max(origin, target)+6
                    or abs(current_pose[3-axis]-pending["fixed_axis"]) > 24):
                raise ValueError("Current pose is outside the interrupted move")
        elif last and (abs(current_pose[1]-last["pan"]) > 6 or abs(current_pose[2]-last["tilt"]) > 6):
            raise ValueError("Gimbal moved after the last recorded point")
        acquire, center = report["acquire"], report["center"]
        report.setdefault("resumed_at", []).append(datetime.now().astimezone().isoformat())
    else:
        initial = current_pose
        report = dict(version=2, config=config, axis=axis, initial=initial, limits=limits,
                      acquire=acquire, center=center, coarse_targets=targets, points=[],
                      started_at=datetime.now().astimezone().isoformat())
    if center is not None and not ends[0] <= center <= ends[1]:
        raise ValueError("Search center is outside the allowed motion range")
    write_json(path, report)

    def elapsed(key):
        return round(max(0, (datetime.now().astimezone() -
                            datetime.fromisoformat(report[key])).total_seconds()), 2)

    def point(target, stage):
        pass_number = report.get("acquisition_pass") if stage == "acquire" else None
        for completed in report["points"]:
            if (completed["stage"], completed["target"], completed.get("acquisition_pass")) == (
                    stage, target, pass_number):
                return completed
        before_pose = stable_pose(gimbal, limits, wait=3)
        original = before_pose[axis]
        report.setdefault("first_motion_at", datetime.now().astimezone().isoformat())
        report["pending"] = {"stage": stage, "target": target, "from": original,
                             "fixed_axis": before_pose[3-axis]}
        write_json(path, report)
        # Keep travel between consecutive commands modest, even on a lost radio link.
        segments = max(1, (abs(target - original) + 127) // 128)
        missed = []
        for index in range(1, segments + 1):
            waypoint = round(original + (target - original) * index / segments)
            before = stable_pose(gimbal, limits, wait=3)[axis]
            try:
                move_in_window(gimbal, limits, axis, waypoint, tolerance=6, timeout=4)
            except TimeoutError:
                gimbal.stop(axis)
                actual = stable_pose(gimbal, limits, wait=3)[axis]
                missed.append({"waypoint": waypoint, "feedback": actual})
                # Measure the actual position after holding. Never advance on a stalled intermediate move.
                if index < segments and (abs(waypoint - actual) >= abs(waypoint - before)
                                         or abs(waypoint - actual) > 46):
                    raise RuntimeError(f"ID {axis} missed intermediate target {waypoint}; feedback {actual}")
        time.sleep((.6 if pass_number == 1 else 2) if stage == "acquire" else 1)
        pose = stable_pose(gimbal, limits, wait=3)
        readings, unavailable = [], []
        management_failures = 0
        for index in range(7):
            reading = None
            try:
                reading = radio.sample()
                management_failures = 0
            except OSError as error:
                management_failures += 1
                unavailable.append(type(error).__name__)
                if management_failures == 2:
                    break
            except PeerNotAssociated:
                management_failures = 0
                unavailable.append("not_associated")
            except PeerTelemetryPending:
                management_failures = 0
                unavailable.append("telemetry_pending")
                report.setdefault("first_peer_seen_elapsed_s", elapsed("first_motion_at"))
            try:
                after = stable_pose(gimbal, limits)
            except PoseNotStationary:
                after = stable_pose(gimbal, limits, wait=2)
            if any(abs(after[sid] - pose[sid]) > 3 for sid in limits):
                unavailable.append("unstable_pose_sample_discarded")
                reading = None
            if reading is not None:
                report.setdefault("first_peer_seen_elapsed_s", elapsed("first_motion_at"))
                readings.append(reading)
            if len(readings) >= 3 or index == 6:
                break
            empty_checks = 2 if pass_number == 1 else 3
            if index + 1 >= empty_checks and unavailable == ["not_associated"] * (index + 1):
                break
            time.sleep(.8 if not readings else .6)
        row = dict(stage=stage, target=target, pan=pose[1], tilt=pose[2], samples=readings,
                   error_steps=pose[axis] - target, missed_waypoints=missed,
                   direction=(target > original) - (target < original),
                   unavailable=unavailable, captured_at=datetime.now().astimezone().isoformat(),
                   elapsed_s=elapsed("first_motion_at"))
        if stage == "acquire":
            row["acquisition_pass"] = report["acquisition_pass"]
        if readings:
            row.update(ap_dbm=median(r["ap_rx_dbm"] for r in readings),
                       station_dbm=median(r["station_rx_dbm"] for r in readings),
                       score=median(min(r["ap_rx_dbm"], r["station_rx_dbm"]) for r in readings))
        if direct_management and management_failures >= 2 and not readings:
            report["pending"]["unavailable"] = unavailable
            write_json(path, report)
            raise RuntimeError("Wired AP management lost; stop and check the cable")
        report["points"].append(row)
        report.pop("pending", None)
        if readings and "first_associated_elapsed_s" not in report:
            report["first_associated_elapsed_s"] = row["elapsed_s"]
        write_json(path, report)
        print(json.dumps({k:v for k,v in row.items() if k != "samples"}), flush=True)
        return row

    reverse = abs(initial[axis] - ends[0]) > abs(initial[axis] - ends[1])
    if not acquire:
        for target in reversed(targets) if reverse else targets:
            point(target, "coarse")
        report["coarse_elapsed_s"] = max(p["elapsed_s"] for p in report["points"] if p["stage"] == "coarse")
    usable = [p for p in report["points"] if p["stage"] == "coarse" and len(p["samples"]) >= 2]
    if acquire or not usable:
        targets = scan_targets(*ends, acquire_step)
        if center is not None and center not in targets:
            targets = sorted([*targets, center])
        travel = targets[::-1] if reverse else targets
        if center is not None:
            cut = travel.index(center)
            travel = [*travel[:cut+1][::-1], *travel[cut+1:]]
        report["acquisition_targets"] = targets
        for pass_number in (1, 2):
            report["acquisition_pass"] = pass_number
            print(f"Acquisition pass {pass_number}/2", flush=True)
            for target in travel if pass_number == 1 else reversed(travel):
                point(target, "acquire")
            usable = [p for p in report["points"] if p["stage"] == "acquire"
                      and p["acquisition_pass"] <= pass_number and len(p["samples"]) >= 2]
            if usable:
                break
    if not usable:
        point(max(ends[0], min(ends[1], initial[axis])), "restore_no_signal")
        report["result"] = dict(status="no_valid_signal",
                                elapsed_s=elapsed("first_motion_at"),
                                ever_associated="first_peer_seen_elapsed_s" in report)
        write_json(path, report)
        return
    ranked = sorted(usable, key=lambda p: p["score"], reverse=True)
    spacing = max(1, round((targets[-1] - targets[0]) / (len(targets)-1)))
    seeds = []
    for row in ranked:
        if row["score"] < ranked[0]["score"] - 10 or len(seeds) == 3:
            break
        if all(abs(row[coordinate]-seed[coordinate]) >= max(92, spacing) for seed in seeds):
            seeds.append(row)
    report["candidate_seeds"] = [row["target"] for row in seeds]
    candidates = []
    for seed in seeds:
        best = seed
        idx = targets.index(seed["target"])
        neighbors = targets[max(0, idx-1):idx+2]
        for div in (4, 16):
            step = max(11, round(spacing/div))
            offsets = (-2, -1, 1, 2) if div == 4 else (-1, 1)
            focus = best["target"]
            for delta in offsets:
                target = focus + delta * step
                if neighbors[0] < target < neighbors[-1] and target not in targets:
                    row = point(target,"refine")
                    if len(row["samples"]) >= 2 and (
                            row["score"] > best["score"] or
                            (row["score"] == best["score"] and
                             abs(row[coordinate]-best[coordinate]) <= 6 and
                             abs(row["error_steps"]) < abs(best["error_steps"]))):
                        best = row
        candidates.append(best)
    best = max(candidates, key=lambda p: p["score"])
    direction = best["direction"]
    current = stable_pose(gimbal, limits, wait=3)[axis]
    if direction and (best["target"] - current) * direction < 24:
        approach = [p for p in report["points"] if
                    (best["target"] - p["target"]) * direction >= 46
                    and (best["target"] - p[coordinate]) * direction >= 24]
        if approach:
            point(min(approach, key=lambda p: abs(p[coordinate] - best["target"]))["target"],
                  "reapproach")
    settled = point(best["target"], "verify")
    comparable = [p for p in report["points"] if abs(p[other] - settled[other]) <= 6]
    weaker = [p for p in comparable if len(p["samples"]) >= 2
              and p["score"] <= settled.get("score", -999) - 2]
    lower = any(p[coordinate] <= settled[coordinate] - 11 for p in weaker)
    upper = any(p[coordinate] >= settled[coordinate] + 11 for p in weaker)
    repeatable = (len(settled["samples"]) >= 2 and abs(settled[coordinate]-best[coordinate]) <= 6
                  and abs(settled[other]-best[other]) <= 6 and settled["score"] >= best["score"]-2)
    report["result"] = dict(status="held_best_measured" if repeatable else "verification_inconclusive",
                            axis=axis, peak_bracketed=lower and upper and repeatable,
                            pan=settled["pan"],tilt=settled["tilt"],ap_dbm=settled.get("ap_dbm"),
                            station_dbm=settled.get("station_dbm"),
                            candidate_elapsed_s=best["elapsed_s"],
                            verification_elapsed_s=settled["elapsed_s"],
                            total_elapsed_s=elapsed("started_at"))
    write_json(path, report)
    print(json.dumps(report["result"]), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ap", type=ipaddress.IPv4Address, default="192.168.1.103")
    parser.add_argument("--source", type=ipaddress.IPv4Address, help="Local wired IPv4 address")
    parser.add_argument("--port", default="COM4")
    parser.add_argument("--axis", type=int, choices=(1, 2))
    parser.add_argument("--acquire", action="store_true", help="Use a dense sweep even if already associated")
    parser.add_argument("--acquire-step", type=int, choices=range(11, 69), metavar="STEPS")
    parser.add_argument("--center", type=int, help="Check this visually aimed or previously verified position first")
    parser.add_argument("--resume", type=Path, metavar="LOG",
                        help="Resume an unfinished search log")
    parser.add_argument("--station-mac", default=STATION_MAC)
    parser.add_argument("--execute", action="store_true")
    args = parser.parse_args()
    if not args.execute:
        parser.error("--execute confirms that the chosen axis's entire configured range is clear")
    path = None
    if args.resume:
        path = args.resume
        saved = json.loads(path.read_text(encoding="utf-8"))
        if saved.get("version") != 2 or "result" in saved:
            parser.error("--resume requires an unfinished log from the current program")
        config = saved["config"]
        if (args.axis not in (None, config["axis"])
                or args.acquire_step not in (None, config["acquire_step"])
                or args.acquire or args.center is not None):
            parser.error("Resume uses the original axis, spacing and search plan")
        args.axis, args.acquire_step = config["axis"], config["acquire_step"]
    else:
        args.axis = args.axis or 1
        args.acquire_step = args.acquire_step or 46
        args.acquire = args.acquire or args.center is not None
    args.web, args.user, args.fingerprint = True, None, ""
    radio = open_radio(args)
    wireless = radio.management_status()
    if not args.resume and not any(isinstance(row, dict) and
                                   str(row.get("mac", "")).lower() == radio.station_mac
                                   for row in (wireless.get("sta") or [])):
        args.acquire = True
    dest = ROOT / "logs" / "alignment"
    dest.mkdir(parents=True, exist_ok=True)
    axis_name = "pan" if args.axis == 1 else "tilt"
    if path is None:
        path = dest / f"{datetime.now():%Y%m%d-%H%M%S-%f}-{axis_name}-coarse.json"
    with Gimbal(args.port) as gimbal:
        configs = {sid: gimbal.config(sid) for sid in (1, 2)}
        if any(c["mode"] != 0 or not c["enabled"] for c in configs.values()):
            raise RuntimeError("Both axes must be enabled in position mode before scanning")
        limits = {sid: (configs[sid]["minimum"], configs[sid]["maximum"]) for sid in (1, 2)}
        print(path, flush=True)
        sweep(gimbal, radio, path, limits, axis=args.axis,
              acquire=args.acquire, acquire_step=args.acquire_step,
              direct_management=args.source is not None, center=args.center,
              identity=dict(ap=str(args.ap), source=str(args.source) if args.source else None,
                            station_mac=radio.station_mac, channel=list(radio.channel)),
              resume=args.resume is not None)


if __name__ == "__main__":
    try:
        main()
    except (Exception, KeyboardInterrupt) as error:
        raise SystemExit(f"Coarse search stopped: {error or type(error).__name__}")
