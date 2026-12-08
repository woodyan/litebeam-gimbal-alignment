"""Compare airOS channel widths using two Ethernet-connected iperf3 hosts."""

import argparse
import csv
from datetime import datetime
import ipaddress
import json
import math
from pathlib import Path
import re
import shutil
import statistics
import subprocess
import threading
import time


PING_REPLY = re.compile(rb"([=<])\s*(\d+)\s*ms\b[^\r\n]*\bTTL\s*=", re.I)


def ping(host):
    result = subprocess.run(
        ["ping.exe", "-4", "-n", "1", "-w", "850", str(host)],
        capture_output=True, timeout=3, check=False,
    )
    match = PING_REPLY.search(result.stdout)
    if not match:
        return None
    return float(match[2]) / 2 if match[1] == b"<" else float(match[2])


def sample_ping(host, stop, samples):
    while not stop.is_set():
        started = time.monotonic()
        try:
            samples.append(ping(host))
        except subprocess.TimeoutExpired:
            samples.append(None)
        stop.wait(max(0, 1 - (time.monotonic() - started)))


def latency(samples):
    replies = sorted(sample for sample in samples if sample is not None)
    return {
        "probes": len(samples),
        "loss_pct": round(100 * (1 - len(replies) / len(samples)), 2) if samples else None,
        "median_ms": statistics.median(replies) if replies else None,
        "p95_ms": replies[math.ceil(0.95 * len(replies)) - 1] if replies else None,
    }


def measure(executable, args, reverse, udp=False):
    command = [
        executable, "-c", str(args.peer), "-p", str(args.port),
        "-J", "-t", str(args.seconds), "-O", "2",
    ]
    if reverse:
        command.append("-R")
    if udp:
        command.extend(["-u", "-b", f"{args.udp_mbps}M", "-l", "1200"])

    stop = threading.Event()
    samples = []
    worker = threading.Thread(target=sample_ping, args=(args.peer, stop, samples))
    worker.start()
    report = None
    error = None
    try:
        result = subprocess.run(
            command, capture_output=True, text=True, encoding="utf-8",
            errors="replace", timeout=args.seconds + 15, check=False,
        )
        try:
            report = json.loads(result.stdout)
        except json.JSONDecodeError:
            error = result.stderr.strip() or "iperf3 did not return JSON"
        if report is not None:
            error = report.get("error") or error
        if result.returncode and not error:
            error = result.stderr.strip() or f"iperf3 exited with {result.returncode}"
    except subprocess.TimeoutExpired:
        error = "iperf3 timed out"
    finally:
        stop.set()
        worker.join()

    metrics = {}
    if report is not None and not error:
        end = report.get("end", {})
        if udp:
            received = end.get("sum_received") or end.get("sum") or {}
            metrics.update(udp_jitter_ms=received.get("jitter_ms"),
                           udp_loss_pct=received.get("lost_percent"))
        else:
            received = end.get("sum_received") or {}
            metrics["tcp_retransmits"] = end.get("sum_sent", {}).get("retransmits")
        if "bits_per_second" in received:
            metrics["received_mbps"] = round(received["bits_per_second"] / 1e6, 2)
        else:
            error = "iperf3 omitted receiver throughput"
    return metrics | {"loaded_ping": latency(samples), "error": error, "iperf3": report}


def enter_channel(width):
    print(f"\nAP 192.168.1.103: apply {width} MHz, verify the station reconnected.")
    print("Read the actual occupied edges from the Dashboard, e.g. 5190-5230.")
    while True:
        value = input(f"{width} MHz actual edges (MHz), or 'skip': ").strip()
        if value.lower() == "skip":
            return None
        match = re.fullmatch(r"(\d{4})\s*-\s*(\d{4})", value)
        if match:
            low, high = map(int, match.groups())
            if 4900 <= low < high <= 6000 and high - low == width:
                return low, high
        print(f"Enter a verified range spanning exactly {width} MHz.")


def save_report(folder, report):
    json_path = folder / "results.json"
    temp = folder / "results.json.tmp"
    temp.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    temp.replace(json_path)
    fields = [
        "width_mhz", "low_mhz", "high_mhz", "trial", "direction", "protocol",
        "received_mbps", "tcp_retransmits", "udp_loss_pct", "udp_jitter_ms",
        "idle_p95_ms", "loaded_p95_ms", "loaded_icmp_loss_pct", "loaded_probes", "error",
    ]
    with (folder / "results.csv").open("w", newline="", encoding="utf-8-sig") as output:
        writer = csv.DictWriter(output, fieldnames=fields)
        writer.writeheader()
        for row in report["runs"]:
            summary = {field: row.get(field) for field in fields}
            summary.update(
                idle_p95_ms=row["idle_ping"]["p95_ms"],
                loaded_p95_ms=row["loaded_ping"]["p95_ms"],
                loaded_icmp_loss_pct=row["loaded_ping"]["loss_pct"],
                loaded_probes=row["loaded_ping"]["probes"],
            )
            writer.writerow(summary)


def print_summary(rows):
    groups = {}
    for row in rows:
        if not row["error"]:
            key = (row["width_mhz"], row["low_mhz"], row["high_mhz"],
                   row["direction"], row["protocol"])
            groups.setdefault(key, []).append(row)
    for (width, low, high, direction, protocol), runs in groups.items():
        mbps = statistics.median(row["received_mbps"] for row in runs)
        p95 = [row["loaded_ping"]["p95_ms"] for row in runs
               if row["loaded_ping"]["p95_ms"] is not None]
        loss = [row["loaded_ping"]["loss_pct"] for row in runs
                if row["loaded_ping"]["loss_pct"] is not None]
        print(f"{width} MHz [{low}-{high}] {direction} {protocol}: "
              f"median {mbps:.2f} Mbps, worst loaded p95 {max(p95, default=None)} ms, "
              f"worst ICMP loss {max(loss, default=None)}%, n={len(runs)}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--peer", required=True, type=ipaddress.IPv4Address,
                        help="IPv4 address of the wired host behind the other radio")
    parser.add_argument("--port", type=int, default=5201)
    parser.add_argument("--widths", type=int, nargs="+", choices=(20, 40, 80),
                        default=[40, 20, 80])
    parser.add_argument("--seconds", type=int, default=15, help="Seconds per direction")
    parser.add_argument("--repeats", type=int, default=2)
    parser.add_argument("--udp-mbps", type=int, default=0,
                        help="Also test UDP loss/jitter in both directions at this fixed rate")
    parser.add_argument("--iperf3", default="iperf3")
    parser.add_argument("--site", default="", help="Site/distance or other test notes")
    parser.add_argument("--output", type=Path, default=Path("logs/bridge_benchmark"))
    args = parser.parse_args()
    if str(args.peer) in {"192.168.1.102", "192.168.1.103"}:
        parser.error("--peer must be an Ethernet test host beyond the radio")
    if not (5 <= args.seconds <= 300 and 1 <= args.repeats <= 10
            and 1 <= args.port <= 65535 and 0 <= args.udp_mbps <= 1000):
        parser.error("Use 5–300 seconds, 1–10 repeats, a valid port and 0–1000 UDP Mbps")
    executable = shutil.which(args.iperf3)
    if not executable:
        parser.error("iperf3 not found. Put it on PATH or pass --iperf3 with its full path.")
    if not shutil.which("ping.exe"):
        parser.error("Windows ping.exe not found")

    started = datetime.now().astimezone()
    folder = args.output / started.strftime("%Y%m%d-%H%M%S-%f")
    folder.mkdir(parents=True)
    report = {
        "started_at": started.isoformat(), "site": args.site,
        "peer": str(args.peer), "port": args.port, "seconds": args.seconds,
        "requested_widths_mhz": args.widths, "repeats": args.repeats,
        "udp_mbps": args.udp_mbps, "runs": [], "skipped_widths_mhz": [],
    }
    save_report(folder, report)
    print(f"Results: {folder.resolve()}", flush=True)
    try:
        for width in args.widths:
            edges = enter_channel(width)
            if edges is None:
                report["skipped_widths_mhz"].append(width)
                save_report(folder, report)
                continue
            idle_samples = []
            for _ in range(5):
                tick = time.monotonic()
                try:
                    idle_samples.append(ping(args.peer))
                except subprocess.TimeoutExpired:
                    idle_samples.append(None)
                time.sleep(max(0, 1 - (time.monotonic() - tick)))
            idle = latency(idle_samples)
            if idle["loss_pct"] == 100:
                print("Peer did not answer ICMP. Throughput tests will still run.")
            for trial in range(1, args.repeats + 1):
                failed = False
                for reverse in ((False, True) if trial % 2 else (True, False)):
                    direction = "peer_to_pc" if reverse else "pc_to_peer"
                    for udp in ([False, True] if args.udp_mbps else [False]):
                        protocol = "UDP" if udp else "TCP"
                        print(f"{width} MHz #{trial} {direction} {protocol}", flush=True)
                        row = measure(executable, args, reverse, udp)
                        row.update(width_mhz=width, low_mhz=edges[0], high_mhz=edges[1],
                                   trial=trial, direction=direction, protocol=protocol,
                                   idle_ping=idle, measured_at=datetime.now().astimezone().isoformat())
                        report["runs"].append(row)
                        save_report(folder, report)
                        print(row["error"] or f"{row['received_mbps']} Mbps; "
                              f"loaded p95 {row['loaded_ping']['p95_ms']} ms", flush=True)
                        if row["error"]:
                            print("Skipping the remaining runs at this width. Check the peer and link.")
                            failed = True
                            break
                    if failed:
                        break
                if failed:
                    break
    except (KeyboardInterrupt, EOFError):
        print(f"Stopped. Completed runs are saved in {folder.resolve()}.")
        return 130
    print_summary(report["runs"])
    if not report["runs"] or any(row["error"] for row in report["runs"]):
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
