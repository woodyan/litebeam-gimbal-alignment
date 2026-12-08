"""Offline LiteBeam alignment: full horizontal acquisition, then local cross fitting."""

import argparse
import json
import math
import signal
import time
from statistics import median
from types import SimpleNamespace

import bridge_alignment as ba


class FieldSearch:
    def __init__(self, gimbal, limits, radio, folder):
        self.g, self.limits, self.radio, self.folder = gimbal, limits, radio, folder
        self.started = time.monotonic()
        self.delta = {1: 49, 2: 49}
        self.offsets = {1: 0, 2: 0}
        self.from_below = {1: False, 2: False}
        self.points = []

    def clamp(self, sid, value):
        low, high = self.limits[sid]
        return round(max(low + 16, min(high - 16, value)))

    def axis_estimate(self, sid, low, mid, high):
        key = 'pan' if sid == 1 else 'tilt'
        left = mid[key] - low[key]
        right = high[key] - mid[key]
        left_slope = (mid['score_db'] - low['score_db']) / left
        right_slope = (high['score_db'] - mid['score_db']) / right
        curvature = (right_slope - left_slope) / (left + right)
        prior = 12 / (9.5 * 4096 / 360) ** 2
        if -4 * prior <= curvature <= -.25 * prior:
            slope = left_slope + curvature * left
        else:
            slope = (high['score_db'] - low['score_db']) / (left + right)
            curvature = -prior
        shift = -slope / (2 * curvature)
        radius = 1.5 * self.delta[sid]
        return self.clamp(sid, mid[key] + max(-radius, min(radius, shift)))


    def move(self, sid, target):
        start = ba.stable_pose(self.g, self.limits, wait=4)[sid]
        segments = max(1, math.ceil(abs(start - target) / 128))
        for index in range(1, segments + 1):
            waypoint = round(start + (target - start) * index / segments)
            try:
                ba.move_in_window(self.g, self.limits, sid, waypoint, 6, 3)
            except TimeoutError:
                self.g.stop(sid)
                actual = ba.stable_pose(self.g, self.limits, wait=4)[sid]
                if index < segments and abs(actual - waypoint) > 30:
                    raise RuntimeError(f'Axis {sid} missed intermediate waypoint {waypoint}, actual {actual}')

    def goto_axis(self, sid, nominal, compensate):
        command = self.clamp(sid, nominal + (self.offsets[sid] if compensate else 0))
        actual = ba.stable_pose(self.g, self.limits, wait=4)[sid]
        if command > actual and self.from_below[sid]:
            self.move(sid, command)
        else:
            pad = max(16, abs(self.offsets[sid]) + 8)
            self.move(sid, max(self.limits[sid][0] + 8, command - pad))
            self.move(sid, command)
        self.from_below[sid] = True
        actual = ba.stable_pose(self.g, self.limits, wait=4)[sid]
        residual = command - actual
        if abs(residual) <= 55 and (sid == 2 or abs(residual) > 6):
            self.offsets[sid] = residual

    def record(self, stage, target=None, axes=(), count=3, settle=.8, empty_checks=2):
        if target:
            target = tuple(self.clamp(sid, target[sid-1]) for sid in (1, 2))
            for sid in axes:
                if stage.startswith('acquire'):
                    self.move(sid, target[sid-1])
                    self.from_below[sid] = False
                else:
                    self.goto_axis(sid, target[sid-1], True)
        time.sleep(settle)
        pose = ba.stable_pose(self.g, self.limits, wait=4)
        values, checks = [], []
        attempts = count + 3
        for index in range(attempts):
            try:
                reading = self.radio.sample()
            except (ba.PeerNotAssociated, ba.PeerTelemetryPending) as error:
                checks.append(type(error).__name__)
            else:
                after = ba.stable_pose(self.g, self.limits, wait=4)
                if any(abs(pose[sid] - after[sid]) > 3 for sid in (1, 2)):
                    raise RuntimeError('Pose changed during RSSI sampling')
                values.append(reading)
            if len(values) >= count:
                break
            if stage.startswith('acquire') and checks == ['PeerNotAssociated'] * empty_checks:
                break
            if index < attempts - 1:
                time.sleep(.85)
        score = median(min(v['ap_rx_dbm'], v['station_rx_dbm']) for v in values) if len(values) >= count else None
        row = dict(stage=stage, target=target, pan=pose[1], tilt=pose[2], score_db=score,
                   ap_dbm=median(v['ap_rx_dbm'] for v in values) if values else None,
                   station_dbm=median(v['station_rx_dbm'] for v in values) if values else None,
                   elapsed_s=round(time.monotonic()-self.started, 2), checks=checks, samples=values)
        self.points.append(row)
        ba.write_json(self.folder/'points.json', self.points)
        print(json.dumps({k:v for k,v in row.items() if k != 'samples'}), flush=True)
        return row

def xy(row):
    return row['pan'], row['tilt']

def best(rows):
    return max((r for r in rows if r['score_db'] is not None),
               key=lambda row: row['score_db'], default=None)

def coarse(s, origin, step):
    low, high = s.limits[1]
    # The same clamp margin applies to the grid and the commanded targets.
    targets = ba.scan_targets(low + 16, high - 16, step)
    if abs(origin[0] - targets[-1]) < abs(origin[0] - targets[0]):
        targets.reverse()
    for scan_pass in (1, 2):
        print(f'Horizontal sweep {scan_pass}/2 ({len(targets)} points)', flush=True)
        rows = []
        for pan in targets:
            rows.append(s.record(f'acquire_{scan_pass}', (pan, origin[1]), (1,),
                                 count=2, settle=.65 if scan_pass == 1 else 1.3,
                                 empty_checks=2 if scan_pass == 1 else 3))
        if best(rows) is not None:
            return rows
        targets.reverse()
    return []


def refine(s, seed):
    center = seed
    best_seen = seed
    for index in range(2):
        targets = list(xy(center))
        mid = s.record(f'cross_{index+1}_center', targets, (1,2))
        if mid['score_db'] is None:
            break
        goals = list(xy(mid))
        cross = [mid]
        span = s.delta
        for sid in (1,2):
            flanks = []
            for direction in (-1,1):
                dest = list(xy(mid))
                dest[sid-1] += direction * span[sid]
                row = s.record(f'cross_{index+1}_{sid}_{direction:+d}', dest,
                               (sid,) if sid==1 else (1,2))
                flanks.append(row)
            cross.extend(flanks)
            key = 'pan' if sid == 1 else 'tilt'
            if all(p['score_db'] is not None for p in flanks) and min(mid[key]-flanks[0][key], flanks[1][key]-mid[key]) >= 12:
                goals[sid-1] = s.axis_estimate(sid, flanks[0], mid, flanks[1])
            elif best([mid,*flanks]) is not mid:
                goals[sid-1] = best(flanks)[key]
        candidate = s.record(f'fit_{index+1}', goals, (1,2))
        best_seen = best([best_seen,candidate,*cross])
        center = best([candidate,*cross])
        if math.dist(xy(mid), xy(center)) <= 11 and mid['score_db'] >= best_seen['score_db'] - 1:
            break

    reference = s.record('candidate', xy(best_seen), (1,2), count=5)
    if reference['score_db'] is None:
        reference = s.record('linked_seed', xy(seed), (1,2), count=5)

    flanks = []
    for sid in (1,2):
        for direction in (-1,1):
            dest = list(xy(reference))
            dest[sid-1] += direction * s.delta[sid]
            row = s.record(f'verify_{sid}_{direction:+d}', dest, (1,2), count=3)
            spacing = direction * (xy(row)[sid-1]-xy(reference)[sid-1])
            other_shift = abs(xy(row)[2-sid]-xy(reference)[2-sid])
            flanks.append(dict(score_db=row['score_db'], axis=sid, direction=direction,
                               separation=spacing, other_shift=other_shift,
                               pan=row['pan'], tilt=row['tilt']))
    held = s.record('final_hold', xy(reference), (1,2), count=6, settle=1.2)
    stable = math.dist(xy(reference),xy(held)) <= 10
    paired = held['score_db'] is not None and reference['score_db'] is not None
    repeat = paired and abs(held['score_db']-reference['score_db']) <= 2
    bracket = paired and all(f['score_db'] is not None and held['score_db']-f['score_db']>=1.5
                             and f['separation']>=23 and f['other_shift']<=10 for f in flanks)
    better = best([held,reference,best_seen])
    if held['score_db'] is None:
        held = s.record('restore_link',xy(seed),(1,2),count=5)
    elif not bracket and better['score_db']-held['score_db']>2:
        alternate = s.record('recheck_stronger',xy(better),(1,2),count=6)
        if best([held,alternate]) is alternate:
            held = alternate
        else:
            held = s.record('restore_held',xy(held),(1,2),count=6)
    return dict(status=('verified_peak' if stable and repeat and bracket else
                        'held_best_measured' if held['score_db'] is not None else 'verification_inconclusive'),
                final=held, seed=seed, best_measured=best_seen, repeatable=stable and repeat,
                peak_bracketed=bracket, flanks=flanks)

def run(s, step):
    before = ba.stable_pose(s.g, s.limits, wait=4)
    origin = before[1], before[2]
    rows = coarse(s, origin, step)
    if not rows:
        held = s.record('restore_no_signal', origin, (1,))
        return dict(status='no_valid_signal', final=held, acquisition_passes=2)
    return refine_from_sweep(s, rows)


def refine_from_sweep(s, rows):
    # Retain at most two separated regions that are competitive on the weak direction.
    leaders = sorted((r for r in rows if r['score_db'] is not None),
                     key=lambda r: r['score_db'], reverse=True)
    seed = leaders[0]
    shortlist = [seed]
    runner_up = next((r for r in leaders[1:] if abs(r['pan'] - seed['pan']) >= 125
                      and r['score_db'] >= seed['score_db'] - 4), None)
    if runner_up is not None:
        first = s.record('coarse_leader_recheck', xy(seed), (1,), count=4)
        second = s.record('coarse_alternate_recheck', xy(runner_up), (1,), count=4)
        rescored = best([first, second])
        if rescored is not None:
            seed = rescored
        shortlist.append(runner_up)
    print(f"Refining horizontal region at {seed['pan']}", flush=True)
    result = refine(s, seed)
    result['coarse_regions'] = shortlist
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', required=True, help='Wired IPv4 address at the remote AP')
    parser.add_argument('--ap', default='192.168.1.103')
    parser.add_argument('--port', default='COM4')
    parser.add_argument('--station-mac', default=ba.STATION_MAC)
    parser.add_argument('--coarse-step', type=int, choices=range(23, 69), default=57)
    parser.add_argument('--execute', action='store_true')
    args = parser.parse_args()
    if not args.execute:
        print(f'Plan: sweep both horizontal endpoints at {args.coarse_step} steps, then cross fit.')
        return
    radio = ba.open_radio(SimpleNamespace(web=True, user=None, fingerprint='', **vars(args)))
    radio.management_status()
    folder = ba.new_log(ba.ROOT / 'logs' / 'alignment', 'coarse-cross')
    print(folder, flush=True)
    with ba.Gimbal(args.port) as gimbal:
        configs = {sid:gimbal.config(sid) for sid in (1, 2)}
        if any(c['mode'] != 0 or not c['enabled'] for c in configs.values()):
            raise RuntimeError('Both axes must be enabled in position mode')
        limits = {sid:(c['minimum'], c['maximum']) for sid,c in configs.items()}
        if any(high - low <= 32 for low,high in limits.values()):
            raise RuntimeError('Gimbal limits are too narrow')
        search = FieldSearch(gimbal, limits, radio, folder)
        result = run(search, args.coarse_step)
        result['channel'] = radio.channel
        result['elapsed_s'] = round(time.monotonic() - search.started, 2)
        ba.write_json(folder / 'result.json', result)
        print(json.dumps({k:v for k,v in result.items()
                          if k not in ('seed','best_measured','flanks','final','coarse_regions')}), flush=True)


if __name__ == '__main__':
    for sig in ('SIGINT', 'SIGTERM', 'SIGBREAK'):
        if hasattr(signal, sig):
            signal.signal(getattr(signal, sig), ba.interrupted)
    main()
