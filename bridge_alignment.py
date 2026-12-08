"""Offline LiteBeam alignment from the Windows PC wired to the AP and gimbal."""

from __future__ import annotations

import argparse
import csv
from datetime import datetime
from getpass import getpass
import ipaddress
from itertools import product
import json
import math
import os
from pathlib import Path
import re
import shutil
import signal
from statistics import median
import subprocess
import sys
import time

from gimbal_control import Gimbal, ROOT
from bridge_snmp import AirOSSNMP
from bridge_web import AirOSWeb, certificate_fingerprint
from bridge_login import load_login, save_login


STATION_MAC = "58:d6:1f:e4:72:d4"
class PeerNotAssociated(RuntimeError):
    """The AP is reachable, but the expected radio has not associated."""


class PeerTelemetryPending(RuntimeError):
    """The paired radio is present but has not reported both receive levels."""


class PoseNotStationary(RuntimeError):
    """Feedback is valid, but the axes have not settled yet."""


FIELDS = (
    "time", "axis", "target", "sample", "pan", "tilt", "ap_rx_dbm",
    "station_rx_dbm", "ap_noise_dbm", "station_noise_dbm",
    "ap_chainrssi_raw", "station_chainrssi_raw", "station_mac",
    "frequency_mhz", "center_mhz", "width_mhz",
    "ap_tx_dbm", "station_tx_dbm", "dl_capacity_kbps", "ul_capacity_kbps",
    "ap_rx_index", "ap_tx_index",
)


def number_dbm(value):
    if type(value) in (int, float) and -130 <= value < 0:
        return value
    return None


def read_peer(payload, expected_mac):
    if not isinstance(payload, list):
        raise ValueError("wstalist did not return a station list")
    matched = [peer for peer in payload if isinstance(peer, dict)
               and str(peer.get("mac", "")).lower() == expected_mac]
    if not matched:
        raise PeerNotAssociated(f"Expected one associated station with MAC {expected_mac}")
    if len(matched) != 1:
        raise RuntimeError(f"Expected one associated station with MAC {expected_mac}")
    station = matched[0]
    remote = station.get("remote")
    if not isinstance(remote, dict):
        raise PeerTelemetryPending("Station-side telemetry is missing")
    ap_rx = number_dbm(station.get("signal"))
    station_rx = number_dbm(remote.get("signal"))
    if ap_rx is None or station_rx is None:
        raise PeerTelemetryPending("Both receive levels are required; inspect wstalist and Dashboard")
    return {
        "station_mac": expected_mac,
        "ap_rx_dbm": ap_rx,
        "station_rx_dbm": station_rx,
        "ap_noise_dbm": number_dbm(station.get("noisefloor")),
        "station_noise_dbm": number_dbm(remote.get("noisefloor")),
        "ap_chainrssi_raw": station.get("chainrssi"),
        "station_chainrssi_raw": remote.get("chainrssi"),
    }


class AirOS:
    def __init__(self, args):
        ssh = shutil.which("ssh")
        if not ssh:
            raise RuntimeError("Install OpenSSH Client on this PC before going offline")
        if not args.user or not re.fullmatch(r"[A-Za-z0-9_.-]+", args.user):
            raise ValueError("Supply the airOS SSH account with --user")
        self.command = [
            ssh, "-T", "-o", "BatchMode=yes", "-o", "StrictHostKeyChecking=yes",
            "-o", "ConnectTimeout=3", "-l", args.user,
        ]
        if args.identity:
            self.command += ["-i", str(args.identity), "-o", "IdentitiesOnly=yes"]
        self.command += [str(args.ap), "wstalist"]
        self.expected_mac = args.station_mac.lower()

    def sample(self):
        result = subprocess.run(
            self.command, capture_output=True, encoding="utf-8", errors="replace",
            check=False, timeout=7,
        )
        if result.returncode:
            raise RuntimeError(f"SSH read failed: {result.stderr.strip() or result.returncode}")
        return read_peer(json.loads(result.stdout), self.expected_mac)


def mounted_limits(gimbal, path):
    mounted = json.loads(path.read_text(encoding="utf-8"))["axes"]
    base = json.loads((ROOT / "gimbal_config.json").read_text(encoding="utf-8"))["axes"]
    limits = {}
    for sid in (1, 2):
        config = gimbal.config(sid)
        if config["mode"] != 0 or config["enabled"] != 1:
            raise RuntimeError(f"Servo {sid} must already be enabled in position mode")
        axis = mounted[str(sid)]
        minimum, maximum = axis["minimum"], axis["maximum"]
        low = max(1024, config["minimum"], base[str(sid)]["minimum"])
        high = min(3072, config["maximum"], base[str(sid)]["maximum"])
        if (type(minimum) is not int or type(maximum) is not int
                or not low <= minimum < maximum <= high):
            raise ValueError(f"Mounted window for ID {sid} must lie inside {low}..{high}")
        limits[sid] = (minimum, maximum)
    return limits


def stable_pose(gimbal, limits, wait=0):
    deadline = time.monotonic() + wait
    previous = None
    steady = 0
    while True:
        pose = {}
        idle = True
        for sid, (low, high) in limits.items():
            state = gimbal.status(sid)
            if state["fault"]:
                raise RuntimeError(f"Servo {sid} faulted; inspect feedback")
            if not low <= state["position"] <= high:
                raise RuntimeError(f"Servo {sid} position outside mounted window")
            idle &= not (state["moving"] or state["speed_steps_s"])
            pose[sid] = state["position"]
        steady = steady + 1 if idle and pose == previous else int(idle)
        if idle and (not wait or steady >= 3):
            return pose
        if time.monotonic() >= deadline:
            raise PoseNotStationary("Both axes must be stationary")
        previous = pose
        time.sleep(.15)


def target_inside(target, bounds, clearance=3):
    low, high = bounds
    if not low + clearance <= target <= high - clearance:
        raise ValueError(f"Target {target} requires {clearance} steps clearance inside {low}..{high}")


def move_in_window(gimbal, limits, sid, target, tolerance=3, timeout=20):
    target_inside(target, limits[sid], tolerance)
    stable_pose(gimbal, limits, wait=3)

    def guard(state):
        for axis, (low, high) in limits.items():
            feedback = state if axis == sid else gimbal.status(axis)
            if feedback["fault"] or not low <= feedback["position"] <= high:
                raise RuntimeError(f"ID {axis} fault or feedback outside mounted window during motion")

    return gimbal.move(sid, target, tolerance=tolerance, timeout=timeout, emit=guard)


def scan_targets(start, end, step):
    if not (1024 <= start <= 3072 and 1024 <= end <= 3072 and step > 0):
        raise ValueError("Use a positive step and endpoints within 1024..3072")
    direction = 1 if end >= start else -1
    return [*range(start, end, direction * step), end]


def scan(args, targets, gimbal, limits, radio_sample, folder):
    tolerance = args.position_tolerance
    for target in targets:
        target_inside(target, limits[args.axis], tolerance)
    initial = stable_pose(gimbal, limits)
    fixed_axis = 3 - args.axis
    metadata = dict(mode="demo" if args.demo else "live", axis=args.axis,
                    initial=initial, limits=limits, targets=targets, samples=args.samples,
                    settle_seconds=args.settle, sample_interval_seconds=args.interval,
                    ap=str(args.ap), station_mac=args.station_mac,
                    channel_note=args.channel_note, position_tolerance=tolerance)
    (folder / "scan.json").write_text(json.dumps(metadata, indent=2), encoding="utf-8")
    radio_sample()  # Abort before moving if the intended wireless peer is unavailable.
    summaries = []
    print(f"Log: {folder}", flush=True)
    with (folder / "samples.csv").open("x", encoding="utf-8-sig", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=FIELDS)
        writer.writeheader()
        for target in targets:
            stable_pose(gimbal, limits)
            move_in_window(gimbal, limits, args.axis, target, tolerance)
            time.sleep(args.settle)
            readings = []
            for sample_index in range(1, args.samples + 1):
                before = stable_pose(gimbal, limits)
                sample = radio_sample()
                pose = stable_pose(gimbal, limits)
                if (abs(pose[args.axis] - target) > tolerance
                        or abs(pose[fixed_axis] - initial[fixed_axis]) > 3
                        or any(abs(pose[sid] - before[sid]) > 3 for sid in limits)):
                    raise RuntimeError("Pose changed during the RF sample")
                stamp = datetime.now().astimezone().isoformat(timespec="milliseconds")
                writer.writerow(dict(time=stamp, axis=args.axis, target=target,
                                     sample=sample_index, pan=pose[1], tilt=pose[2], **sample))
                stream.flush()
                readings.append(sample)
                if sample_index < args.samples:
                    time.sleep(args.interval)
            ap = median(row["ap_rx_dbm"] for row in readings)
            station = median(row["station_rx_dbm"] for row in readings)
            scores = [min(row["ap_rx_dbm"], row["station_rx_dbm"]) for row in readings]
            point = dict(target=target, ap_median_dbm=ap, station_median_dbm=station,
                         score_dbm=median(scores))
            print(json.dumps(point), flush=True)
            summaries.append(point)
            pending = folder / "points.json.tmp"
            pending.write_text(json.dumps(summaries, indent=2), encoding="utf-8")
            pending.replace(folder / "points.json")
    return summaries


class DemoGimbal:
    def __init__(self):
        self.pose = {1: 2048, 2: 2048}
        self.sample_index = 0

    def move(self, sid, target, **options):
        self.pose[sid] = target

    def status(self, sid):
        return dict(position=self.pose[sid], fault=0, moving=0, speed_steps_s=0)

    def sample(self):
        distance = math.hypot(self.pose[1] - 2059, self.pose[2] - 2048)
        self.sample_index += 1
        rx = round(-54 - distance / 4 + (self.sample_index % 3 - 1), 1)
        return read_peer([{
            "mac": STATION_MAC, "signal": rx, "noisefloor": -94,
            "remote": {"signal": rx - 2, "noisefloor": -93},
        }], STATION_MAC)


def new_log(root, label):
    path = root / f"{datetime.now():%Y%m%d-%H%M%S-%f}-{label}"
    path.mkdir(parents=True)
    return path


def open_radio(args):
    if args.web:
        settings = load_login(args.ap)
        if settings and (not args.user or args.user == settings["username"]):
            username, password = settings["username"], settings["password"]
            fingerprint = args.fingerprint or settings["fingerprint"]
        else:
            if not args.fingerprint:
                raise ValueError("Use save-web-login once or supply --fingerprint")
            username = args.user or input("airOS username: ").strip()
            password = getpass("airOS password: ")
            fingerprint = args.fingerprint
        client = AirOSWeb(args.ap, fingerprint, username, password, getattr(args, "source", None))
        return WebRadio(client, args.station_mac.lower())
    if not args.snmp:
        return AirOS(args)
    community = os.environ.get("AIROS_SNMP_COMMUNITY") or getpass("SNMP community: ")
    if not community:
        raise ValueError("SNMP community is required")
    return AirOSSNMP(args.ap, args.station, community.encode("utf-8"), args.station_mac)


class WebRadio:
    def __init__(self, client, station_mac):
        self.client, self.station_mac = client, station_mac
        self.channel = None

    def management_status(self):
        wireless = self.client.status()["wireless"]
        if wireless.get("mode") != "ap-ptp":
            raise RuntimeError("airOS endpoint is not the remote AP PtP")
        channel = tuple(wireless.get(name) for name in ("frequency", "center1_freq", "chanbw"))
        if any(type(n) is not int or n <= 0 for n in channel):
            raise RuntimeError("Missing airOS operating channel")
        if self.channel is not None and channel != self.channel:
            raise RuntimeError("airOS operating channel changed during measurement")
        self.channel = channel
        return wireless

    def sample(self):
        wireless = self.management_status()
        channel = self.channel
        stations = wireless.get("sta") or []
        peer = read_peer(stations, self.station_mac)
        remote = next(row["remote"] for row in wireless["sta"]
                      if isinstance(row, dict) and str(row.get("mac", "")).lower() == self.station_mac)
        polling = wireless.get("polling") or {}
        return dict(peer, frequency_mhz=channel[0], center_mhz=channel[1], width_mhz=channel[2],
                    ap_tx_dbm=wireless.get("txpower"), station_tx_dbm=remote.get("tx_power"),
                    dl_capacity_kbps=polling.get("dl_capacity"),
                    ul_capacity_kbps=polling.get("ul_capacity"),
                    ap_rx_index=wireless.get("rx_idx"), ap_tx_index=wireless.get("tx_idx"))


def write_json(path, data):
    pending = path.with_suffix(".json.tmp")
    pending.write_text(json.dumps(data, indent=2), encoding="utf-8")
    pending.replace(path)


def record_baseline(args):
    radio = open_radio(args)
    folder = new_log(args.output, "baseline")

    def read_pose():
        if not args.with_gimbal:
            return None
        with Gimbal(args.port) as gimbal:
            return {sid: gimbal.status(sid) for sid in (1, 2)}

    before = read_pose()
    report = dict(ap=str(args.ap), note=args.note, gimbal_before=before, samples=[])
    path = folder / "baseline.json"
    for index in range(args.count):
        at = datetime.now().astimezone().isoformat()
        try:
            sample = dict(associated=True, **radio.sample())
        except (PeerNotAssociated, PeerTelemetryPending) as error:
            sample = dict(associated=isinstance(error, PeerTelemetryPending), telemetry_ready=False)
            if isinstance(radio, WebRadio):
                frequency, center, width = radio.channel
                sample.update(frequency_mhz=frequency, center_mhz=center, width_mhz=width)
        report["samples"].append(dict(at=at, **sample))
        write_json(path, report)
        if index + 1 < args.count:
            time.sleep(args.interval)
    report["gimbal_after"] = read_pose()
    for key in ("ap", "station"):
        for row in report["samples"]:
            rx, noise = row.get(f"{key}_rx_dbm"), row.get(f"{key}_noise_dbm")
            if rx is not None and noise is not None:
                row[f"{key}_signal_minus_noise_db"] = rx - noise
    summary = {}
    for key in dict.fromkeys(k for row in report["samples"] for k in row):
        if key.endswith(("_dbm", "_db", "_mhz", "_kbps")):
            values = [row[key] for row in report["samples"] if row.get(key) is not None]
            if values:
                summary[key] = dict(median=median(values), minimum=min(values), maximum=max(values))
    report["summary"] = summary
    report["associated_samples"] = sum(row["associated"] for row in report["samples"])
    write_json(path, report)
    print(json.dumps(summary, indent=2))
    if not report["associated_samples"]:
        print("Management reachable; no paired station. Use bridge_pan_coarse.py --acquire --execute to search.")
    elif not any("ap_rx_dbm" in row for row in report["samples"]):
        print("Paired station detected; waiting for both receive levels.")
    print(f"Baseline log: {path}")


def optimize(args, gimbal, limits, radio_sample, folder):
    """Search near visually aligned boresight, then validate and hold the winner."""
    initial = stable_pose(gimbal, limits, wait=3)
    origin = initial[1], initial[2]
    coarse, fine = (args.coarse_step, args.tilt_step or args.coarse_step), args.fine_step
    grid_center = (args.center_pan if args.center_pan is not None else origin[0], origin[1])
    tolerance = args.position_tolerance
    for sid in (1, 2):
        center, step = grid_center[sid - 1], coarse[sid - 1]
        target_inside(center - step, limits[sid], tolerance)
        target_inside(center + step, limits[sid], tolerance)
        target_inside(initial[sid], limits[sid], tolerance)
    radio_sample()
    write_json(folder / "scan.json", dict(
        mode="demo" if args.demo else "live", origin=origin, limits=limits,
        grid_center=grid_center, coarse_steps=coarse, fine_step=fine,
        position_tolerance=tolerance, samples=args.samples,
        settle_seconds=args.settle, sample_interval_seconds=args.interval,
        flank_drop_db=args.flank_drop, ap=str(args.ap), station_mac=args.station_mac,
        channel_note=args.channel_note,
    ))
    print(f"Log: {folder}", flush=True)
    points = []

    with (folder / "samples.csv").open("x", encoding="utf-8-sig", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=("stage", "target_pan", "target_tilt", *FIELDS))
        writer.writeheader()

        def probe(target, stage):
            for sid, value in enumerate(target, 1):
                target_inside(value, limits[sid], tolerance)
            for sid, value in enumerate(target, 1):
                if stable_pose(gimbal, limits, wait=3)[sid] != value:
                    move_in_window(gimbal, limits, sid, value, tolerance)
            time.sleep(args.settle)
            stable_pose(gimbal, limits, wait=3)
            readings = []
            for index in range(1, args.samples + 1):
                before = stable_pose(gimbal, limits)
                reading = radio_sample()
                after = stable_pose(gimbal, limits)
                if any(abs(after[sid] - target[sid - 1]) > tolerance
                       or abs(after[sid] - before[sid]) > 3 for sid in limits):
                    raise RuntimeError("Pose changed during the RF sample")
                writer.writerow(dict(
                    stage=stage, target_pan=target[0], target_tilt=target[1],
                    time=datetime.now().astimezone().isoformat(timespec="milliseconds"),
                    sample=index, pan=after[1], tilt=after[2], **reading,
                ))
                stream.flush()
                readings.append(reading)
                if index < args.samples:
                    time.sleep(args.interval)
            point = dict(
                stage=stage, target=target, position=(after[1], after[2]),
                ap_median_dbm=median(row["ap_rx_dbm"] for row in readings),
                station_median_dbm=median(row["station_rx_dbm"] for row in readings),
                score_dbm=median(min(row["ap_rx_dbm"], row["station_rx_dbm"])
                                 for row in readings),
            )
            points.append(point)
            write_json(folder / "points.json", points)
            print(json.dumps(point), flush=True)
            return point

        def rank(point):
            return point["score_dbm"], -math.dist(origin, point["target"])

        baseline = probe(origin, "baseline")
        def in_grid(target):
            return all(abs(value - center) <= step
                       for value, center, step in zip(target, grid_center, coarse))

        coarse_points = [baseline] if in_grid(origin) else []
        for pan, tilt in product((-coarse[0], 0, coarse[0]), (-coarse[1], 0, coarse[1])):
            target = grid_center[0] + pan, grid_center[1] + tilt
            if target != origin:
                coarse_points.append(probe(target, "coarse"))
        center = max(coarse_points, key=rank)["target"]
        fine_points = []
        for pan, tilt in product((-fine, 0, fine), repeat=2):
            target = center[0] + pan, center[1] + tilt
            if in_grid(target):
                fine_points.append(probe(target, "fine"))
        winner = max([*coarse_points, *fine_points], key=rank)
        target = winner["target"]
        flanks = []
        for axis in (0, 1):
            for direction in (-1, 1):
                edge = list(target)
                edge[axis] = grid_center[axis] + direction * coarse[axis]
                if abs(edge[axis] - target[axis]) >= fine:
                    flanks.append(tuple(edge))
        checked = []
        reason = "peak_at_scan_edge" if len(flanks) != 4 else None
        if not reason:
            checked = [probe(flank, "flank") for flank in flanks]
            for index, point in enumerate(checked):
                axis, direction = index // 2, (-1, 1)[index % 2]
                if ((point["position"][axis] - winner["position"][axis]) * direction < fine
                        or abs(point["position"][1 - axis] - winner["position"][1 - axis]) > tolerance):
                    reason = "measured_flanks_do_not_bracket_peak"
                    break
        reference = probe(origin, "baseline_repeat")
        confirmation = None
        if not reason:
            confirmation = probe(target, "candidate_repeat")
            if any(abs(a-b) > tolerance for a, b in zip(confirmation["position"], winner["position"])):
                reason = "candidate_position_did_not_repeat"
            elif abs(reference["score_dbm"] - baseline["score_dbm"]) >= args.flank_drop:
                reason = "baseline_changed"
            elif any(confirmation["score_dbm"] - point["score_dbm"] < args.flank_drop
                     for point in checked):
                reason = "flanks_not_lower"
            elif target != origin and confirmation["score_dbm"] < reference["score_dbm"] + 1:
                reason = "improvement_below_1_db"
        held = reference
        if not reason:
            held = confirmation
        elif confirmation is not None and target != origin:
            held = probe(origin, "restore_baseline")
        result = dict(
            status="held_candidate" if not reason else "held_baseline",
            reason=reason, candidate=target, final_position=held["position"],
            final_score_dbm=held["score_dbm"], baseline_score_dbm=reference["score_dbm"],
        )
        write_json(folder / "result.json", result)
        print(json.dumps(result), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="COM4")
    parser.add_argument("--ap", type=ipaddress.IPv4Address, default="192.168.1.103")
    parser.add_argument("--source", type=ipaddress.IPv4Address, help="Bind HTTPS to this local Ethernet address")
    parser.add_argument("--user")
    parser.add_argument("--identity", type=Path, help="Existing SSH private key path")
    parser.add_argument("--station-mac", default=STATION_MAC)
    transport = parser.add_mutually_exclusive_group()
    transport.add_argument("--snmp", action="store_true", help="Read both radios using SNMP v2c")
    transport.add_argument("--web", action="store_true", help="Read remote AP over authenticated HTTPS")
    parser.add_argument("--fingerprint", default="", help="Verified AP TLS certificate SHA-256 fingerprint")
    parser.add_argument("--station", type=ipaddress.IPv4Address, default="192.168.1.102")
    parser.add_argument("--output", type=Path, default=ROOT / "logs" / "alignment")
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("status", help="Read two servos without moving")
    sub.add_parser("sample", help="Read bidirectional RSSI; no serial access")
    baseline = sub.add_parser("baseline", help="Record stationary radio samples to JSON")
    baseline.add_argument("--count", type=int, choices=range(1, 61), metavar="N", default=6)
    baseline.add_argument("--interval", type=float, default=2)
    baseline.add_argument("--with-gimbal", action="store_true", help="Read both axes before and after")
    baseline.add_argument("--note", default="", help="Describe the location and antenna placement")
    sub.add_parser("fingerprint", help="Print observed AP TLS fingerprint without logging in")
    sub.add_parser("save-web-login", help="Verify and save a login under the current Windows account")
    jog = sub.add_parser("jog", help="Move a single axis by a relative number of encoder steps")
    jog.add_argument("--steps", type=int, required=True)
    sweep = sub.add_parser("scan", help="Plan or execute a one-direction single-axis scan")
    sweep.add_argument("--start", type=int, required=True)
    sweep.add_argument("--end", type=int, required=True)
    sweep.add_argument("--step", type=int, default=11)
    sweep.add_argument("--position-tolerance", type=int, choices=range(3, 7), default=3)
    sweep.add_argument("--restore", action="store_true",
                       help="After a completed live scan, restore the initial holding target")
    align = sub.add_parser("optimize", help="Find, verify and hold a peak near visual boresight")
    align.add_argument("--coarse-step", type=int, default=46, help="Search radius in encoder steps")
    align.add_argument("--center-pan", type=int, help="Visually estimated center of the horizontal search")
    align.add_argument("--tilt-step", type=int, help="Independent tilt search radius in encoder steps")
    align.add_argument("--position-tolerance", type=int, choices=range(3, 7), default=3)
    align.add_argument("--fine-step", type=int, default=11)
    align.add_argument("--flank-drop", type=float, default=2, help="Minimum falloff on all four flanks in dB")
    align.add_argument("--aim-confirmed", action="store_true", help="Both antennas visually aimed at the peer")
    align.add_argument("--envelope", type=Path, help="Measured safe range of both mounted axes")
    for command in (sweep, align):
        command.add_argument("--samples", type=int, default=5)
        command.add_argument("--settle", type=float, default=1)
        command.add_argument("--interval", type=float, default=1)
        command.add_argument("--channel-note", default="", help="Actual frequency range and width from Dashboard")
        mode = command.add_mutually_exclusive_group()
        mode.add_argument("--execute", action="store_true")
        mode.add_argument("--demo", action="store_true", help="Run with simulated radio and gimbal")
    for command in (jog, sweep):
        command.add_argument("--axis", type=int, choices=(1, 2), required=True)
        command.add_argument("--envelope", type=Path, help="Measured safe range of both mounted axes")

    args = parser.parse_args()
    if args.command == "fingerprint":
        print(certificate_fingerprint(args.ap, args.source))
        return
    if args.command == "save-web-login":
        if not re.fullmatch(r"[0-9a-fA-F]{64}", args.fingerprint.replace(":", "")):
            parser.error("save-web-login requires the AP's verified SHA-256 fingerprint")
        user = args.user or input("airOS username: ").strip()
        password = getpass("airOS password (saved for this Windows user): ")
        client = AirOSWeb(args.ap, args.fingerprint, user, password, args.source)
        radio = WebRadio(client, args.station_mac.lower())
        radio.management_status()
        try:
            sample = dict(associated=True, **radio.sample())
        except (PeerNotAssociated, PeerTelemetryPending) as error:
            sample = dict(associated=isinstance(error, PeerTelemetryPending), telemetry_ready=False,
                          frequency_mhz=radio.channel[0], width_mhz=radio.channel[2])
        save_login(args.ap, args.fingerprint, user, password)
        print("Saved and verified local Windows login.", flush=True)
        print(json.dumps(sample), flush=True)
        return
    if args.command == "status":
        with Gimbal(args.port) as gimbal:
            for sid in (1, 2):
                print(json.dumps({"config": gimbal.config(sid), "status": gimbal.status(sid)}))
        return
    if args.command == "sample":
        print(json.dumps(open_radio(args).sample(), indent=2))
        return
    if args.command == "baseline":
        if not .5 <= args.interval <= 30:
            parser.error("Baseline interval must be 0.5–30 seconds")
        record_baseline(args)
        return
    if args.command in ("scan", "optimize"):
        if (not 3 <= args.samples <= 30 or not .5 <= args.settle <= 30
                or not .5 <= args.interval <= 30):
            parser.error("Use 3–30 samples and settle/interval values from 0.5 to 30 seconds")
    if args.command == "optimize":
        if not (11 <= args.fine_step < args.coarse_step <= 114
                and (args.tilt_step is None or args.fine_step < args.tilt_step <= 114)
                and args.fine_step > args.position_tolerance
                and .5 <= args.flank_drop <= 10):
            parser.error("Use 11 <= fine step < coarse step <= 114 and 0.5–10 dB flank drop")
        if args.demo:
            demo = DemoGimbal()
            demo.pose[2] = 2059
            optimize(args, demo, {1: (1024, 3072), 2: (1024, 3072)},
                     demo.sample, new_log(args.output, "optimize-demo"))
        elif args.execute:
            if not args.envelope or not args.aim_confirmed:
                parser.error("Live optimization requires --envelope and --aim-confirmed")
            radio = open_radio(args)
            with Gimbal(args.port) as gimbal:
                optimize(args, gimbal, mounted_limits(gimbal, args.envelope), radio.sample,
                         new_log(args.output, "optimize-live"))
        else:
            print(f"Plan: 3x3 grid at +/-{args.coarse_step} steps around current aim; "
                  f"refine at {args.fine_step} steps and verify all four flanks.")
        return
    if args.command == "scan":
        targets = scan_targets(args.start, args.end, args.step)
        print(f"ID {args.axis} targets: {targets}", flush=True)
        if args.demo:
            demo = DemoGimbal()
            folder = new_log(args.output, "demo")
            points = scan(args, targets, demo, {1: (1024, 3072), 2: (1024, 3072)},
                          demo.sample, folder)
        elif not args.execute:
            return
        else:
            if not args.envelope:
                parser.error("Live motion requires --envelope with measured mounted limits")
            radio = open_radio(args)
            with Gimbal(args.port) as gimbal:
                limits = mounted_limits(gimbal, args.envelope)
                original_target = gimbal.word(args.axis, 42) if args.restore else None
                if original_target is not None:
                    target_inside(original_target, limits[args.axis], args.position_tolerance)
                    if abs(stable_pose(gimbal, limits)[args.axis] - original_target) > args.position_tolerance:
                        raise RuntimeError("Initial position differs from the holding target")
                folder = new_log(args.output, "live")
                points = scan(args, targets, gimbal, limits, radio.sample, folder)
                if original_target is not None:
                    stable_pose(gimbal, limits)
                    restored = move_in_window(gimbal, limits, args.axis, original_target,
                                              args.position_tolerance)
                    write_json(folder / "restored.json", restored)
                    print(f"Restored axis {args.axis} to target {original_target}; "
                          f"feedback {restored['position']}", flush=True)
        best = max(points, key=lambda point: point["score_dbm"])
        print(f"Candidate: {json.dumps(best)}")
        return
    if not args.envelope:
        parser.error("A jog requires --envelope with measured mounted limits")
    if not 1 <= abs(args.steps) <= 23:
        parser.error("A jog must be 1–23 encoder steps (about 2 degrees maximum)")
    with Gimbal(args.port) as gimbal:
        limits = mounted_limits(gimbal, args.envelope)
        target = stable_pose(gimbal, limits)[args.axis] + args.steps
        target_inside(target, limits[args.axis])
        print(json.dumps(move_in_window(gimbal, limits, args.axis, target)))


def interrupted(signum, frame):
    raise KeyboardInterrupt(f"Signal {signum}")


if __name__ == "__main__":
    for sig in ("SIGINT", "SIGTERM", "SIGBREAK"):
        if hasattr(signal, sig):
            signal.signal(getattr(signal, sig), interrupted)
    try:
        main()
    except (Exception, KeyboardInterrupt) as error:
        print(f"Alignment stopped: {error or type(error).__name__}", file=sys.stderr)
        sys.exit(1)
