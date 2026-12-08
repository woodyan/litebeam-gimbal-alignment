"""ST-3215-C018 control. Only motion registers are written; EPROM is untouched."""
from __future__ import annotations

import argparse
import csv
import json
import math
import signal
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / '.python-deps'))
SDK = ROOT / 'feite/飞特协议-单片机例程/本地例程-下载时间2025年12月19日/FTServo_Python-main'
sys.path.insert(0, str(ROOT / 'vendor' if (ROOT / 'vendor' / 'scservo_sdk').is_dir() else SDK))


class Gimbal:
    def __init__(self, port='COM4', baud=1000000):
        from scservo_sdk import PortHandler, sms_sts
        self.port = PortHandler(port)
        self.servo = sms_sts(self.port)
        self.baud = baud
        self.active = set()

    def event(self, kind, sid, detail):
        entry = dict(time=time.time(), event=kind, id=sid, detail=str(detail))
        try:
            folder = ROOT / 'logs'
            folder.mkdir(exist_ok=True)
            with (folder/'safety_events.jsonl').open('a',encoding='utf-8') as f:
                f.write(json.dumps(entry, ensure_ascii=False)+'\n')
        except OSError as e:
            print(f'Cannot persist safety log: {e}',file=sys.stderr)

    def __enter__(self):
        if not self.port.setBaudRate(self.baud):
            raise RuntimeError('Cannot open serial port')
        return self

    def __exit__(self, *args):
        try:
            if args[1] is not None:
                self.event('operation_aborted', None, args[1])
            for sid in sorted(self.active.copy()):
                try:
                    self.stop(sid)
                except Exception as e:
                    self.event('stop_failed', sid, e)
                    print(f'STOP FAILED ID {sid}: {e}; physical stop is not confirmed', file=sys.stderr)
        finally:
            self.port.closePort()

    def stop(self, sid):
        """Fresh feedback only. Never enable torque or clear a protection fault."""
        s = self.status(sid)
        c = self.config(sid)
        if s['fault'] or c['mode'] != 0 or c['enabled'] != 1:
            raise RuntimeError('Cannot hold a faulted, disabled or non-position servo')
        if not c['minimum'] <= s['position'] <= c['maximum']:
            raise RuntimeError('Feedback outside limits; refusing a corrective move')
        self.check(*self.servo.write2ByteTxRx(sid, 42, s['position']))
        self.active.add(sid)
        until = time.monotonic()+2
        while time.monotonic() < until:
            s = self.status(sid)
            if s['fault']:
                raise RuntimeError(f"Fault while stopping: {s['fault']}")
            if not s['moving'] and s['speed_steps_s'] == 0:
                self.active.discard(sid)
                self.event('hold_confirmed', sid, s['position'])
                return s
            time.sleep(.05)
        raise TimeoutError('Hold sent but stop not confirmed')

    def check(self, result, error):
        if result != 0:
            raise RuntimeError(self.servo.getTxRxResult(result))
        if error:
            raise RuntimeError(self.servo.getRxPacketError(error))

    def read(self, sid, address, length):
        data, result, error = self.servo.readTxRx(sid, address, length)
        self.check(result, error)
        return data

    def word(self, sid, address):
        b = self.read(sid, address, 2)
        return b[0] | b[1] << 8

    def config(self, sid):
        return dict(id=sid, minimum=self.word(sid, 9), maximum=self.word(sid, 11),
                    phase=self.read(sid, 18, 1)[0], mode=self.read(sid, 33, 1)[0],
                    enabled=self.read(sid, 40, 1)[0])

    def status(self, sid):
        b = self.read(sid, 56, 15)
        word = lambda i: b[i] | b[i+1] << 8
        position = self.servo.scs_tohost(word(0), 15)
        phase = self.read(sid, 18, 1)[0]
        # Phase bit 2 selects steps/s versus 50 steps/s.
        speed_factor = 1 if phase & 4 else 50
        return dict(time=time.time(), monotonic=time.monotonic(), id=sid,
                    position=position, degrees=position * 360 / 4096,
                    speed_steps_s=self.servo.scs_tohost(word(2), 15)*speed_factor,
                    load_raw=self.servo.scs_tohost(word(4), 10),
                    voltage=b[6]*0.1, temperature=b[7],
                    fault=b[9], moving=b[10], current_mA=word(13)*6.5)

    def move(self, sid, position, speed=None, acceleration=None, timeout=20, emit=None, tolerance=3):
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError('Timeout must be finite and positive')
        c = self.config(sid)
        if c['mode'] != 0:
            raise ValueError('Requires existing position mode 0; no mode is changed')
        if c['enabled'] != 1:
            raise ValueError('Torque is not enabled; enable it in FD first')
        if c['minimum'] >= c['maximum']:
            raise ValueError('Invalid or disabled position limits')
        axis = json.loads((ROOT / 'gimbal_config.json').read_text(encoding='utf-8'))['axes'][str(sid)]
        lo, hi = axis['minimum'], axis['maximum']
        if not 1024 <= lo < hi <= 3072:
            raise ValueError('Software envelope must stay within original 1024..3072 limits')
        c['minimum'], c['maximum'] = max(c['minimum'], lo), min(c['maximum'], hi)
        if not c['minimum'] <= position <= c['maximum']:
            raise ValueError(f"Target outside [{c['minimum']}, {c['maximum']}]")
        if not isinstance(position, int) or not 0 <= tolerance <= 6:
            raise ValueError('Position must be integer; tolerance must be 0..6 steps')
        # Do not alter any FD programming field, including speed/acceleration.
        existing_speed = self.word(sid, 46) * (1 if c['phase'] & 4 else 50)
        existing_acc = self.read(sid, 41, 1)[0]
        if (speed is not None and speed != existing_speed) or (acceleration is not None and acceleration != existing_acc):
            raise ValueError('Speed/acceleration changes require user approval; only target position is written')
        initial = self.status(sid)
        if initial['fault']:
            raise RuntimeError(f"Servo {sid} fault before motion: {initial['fault']}")
        self.active.add(sid)  # Also covers a lost acknowledgement after dispatch.
        self.check(*self.servo.write2ByteTxRx(sid, 42, position))
        deadline = time.monotonic() + timeout
        stable = 0
        while time.monotonic() < deadline:
            s = self.status(sid)
            if emit:
                emit(s)
            if s['fault']:
                raise RuntimeError(f"Servo {sid} fault: {s['fault']}")
            stable = stable+1 if abs(s['position']-position) <= tolerance and not s['moving'] and s['speed_steps_s'] == 0 else 0
            if stable >= 3:
                self.active.discard(sid)
                return s
            time.sleep(0.1)
        raise TimeoutError(f'Servo {sid} did not settle at {position}; inspect feedback')


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--port', default='COM4')
    p.add_argument('--baud', type=int, default=1000000)
    p.add_argument('--csv', type=Path, help='Record timestamped feedback')
    sub = p.add_subparsers(dest='command', required=True)
    sub.add_parser('status', help='Read both servos; no writes')
    sub.add_parser('stop', help='Request hold at fresh feedback positions; keep enable unchanged')
    m = sub.add_parser('move')
    m.add_argument('--id', type=int, choices=[1, 2], required=True)
    target = m.add_mutually_exclusive_group(required=True)
    target.add_argument('--position', type=int)
    target.add_argument('--degrees', type=float, help='Absolute encoder angle, not geographic bearing')
    scan = sub.add_parser('scan', help='Step, settle, dwell; no radio measurement yet')
    scan.add_argument('--id', type=int, choices=[1, 2], required=True)
    scan.add_argument('--start', type=int, required=True)
    scan.add_argument('--end', type=int, required=True)
    scan.add_argument('--step', type=int, default=114)
    scan.add_argument('--dwell', type=float, default=1)
    for q in (m, scan):
        q.add_argument('--speed', type=int, default=None, help='Assert existing steps/s; does not change it')
        q.add_argument('--acceleration', type=int, default=None, help='Assert existing acceleration; does not change it')
        q.add_argument('--timeout', type=float, default=20)
    args = p.parse_args()
    output = args.csv.open('w', newline='', encoding='utf-8-sig') if args.csv else None
    writer = None
    def emit(s):
        nonlocal writer
        print(json.dumps(s, ensure_ascii=False), flush=True)
        if output:
            if writer is None:
                writer = csv.DictWriter(output, fieldnames=list(s))
                writer.writeheader()
            writer.writerow(s)
            output.flush()
    try:
        with Gimbal(args.port, args.baud) as g:
            if args.command == 'status':
                for sid in (1, 2):
                    print(json.dumps(g.config(sid)))
                    emit(g.status(sid))
            elif args.command == 'stop':
                errors = []
                for sid in (1, 2):
                    try:
                        emit(g.stop(sid))
                    except Exception as e:
                        errors.append(f'ID {sid}: {e}')
                if errors:
                    raise RuntimeError('; '.join(errors))
            elif args.command == 'move':
                pos = args.position if args.position is not None else round(args.degrees*4096/360)
                g.move(args.id, pos, args.speed, args.acceleration, args.timeout, emit)
            else:
                if args.step <= 0 or not math.isfinite(args.dwell) or args.dwell < 0 or not math.isfinite(args.timeout) or args.timeout <= 0:
                    raise ValueError('Invalid scan timing or step')
                c = g.config(args.id)
                if not (c['minimum'] <= min(args.start,args.end) <= max(args.start,args.end) <= c['maximum']):
                    raise ValueError('Scan endpoints outside configured limits')
                direction = 1 if args.end >= args.start else -1
                targets = list(range(args.start, args.end, direction*args.step)) + [args.end]
                for pos in targets:
                    g.move(args.id, pos, args.speed, args.acceleration, args.timeout, emit)
                    until = time.monotonic()+args.dwell
                    while time.monotonic() < until:
                        s = g.status(args.id)
                        emit(s)
                        if s['fault']:
                            raise RuntimeError(f"Servo fault: {s['fault']}")
                        time.sleep(0.1)
    finally:
        if output:
            output.close()


if __name__ == '__main__':
    def interrupted(signum, frame):
        raise KeyboardInterrupt(f'Signal {signum}: stop requested')
    for name in ('SIGINT', 'SIGTERM', 'SIGBREAK'):
        if hasattr(signal, name):
            signal.signal(getattr(signal, name), interrupted)
    try:
        main()
    except (Exception, KeyboardInterrupt) as e:
        print(f'ERROR: {e}', file=sys.stderr)
        sys.exit(1)
