import io
import json
from contextlib import redirect_stdout
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from bridge_alignment import DemoGimbal, PeerNotAssociated, PeerTelemetryPending
from bridge_pan_coarse import sweep


class Rig(DemoGimbal):
    def move(self, sid, target, emit=None, **options):
        self.pose[sid] = target
        if emit:
            emit(self.status(sid))


class CoarseSearchTests(unittest.TestCase):
    limits = {1: (1830, 2290), 2: (1900, 2200)}

    def setUp(self):
        folder = TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.path = Path(folder.name) / "scan.json"
        self.gimbal = Rig()
        sleeper = patch("bridge_pan_coarse.time.sleep")
        sleeper.start()
        self.addCleanup(sleeper.stop)

    def scan(self, sample, **options):
        with redirect_stdout(io.StringIO()):
            sweep(self.gimbal, type("Radio", (), {"sample": staticmethod(sample)})(),
                  self.path, self.limits, acquire=True, direct_management=True, **options)
        return json.loads(self.path.read_text())

    def test_two_sweeps_without_association(self):
        def sample():
            raise PeerNotAssociated()

        report = self.scan(sample, center=2048)
        passes = [[p["target"] for p in report["points"] if p.get("acquisition_pass") == n]
                  for n in (1, 2)]
        self.assertEqual(passes[0][0], 2048)
        self.assertEqual(passes[0], passes[1][::-1])
        self.assertEqual(set(passes[0]), set(report["acquisition_targets"]))
        self.assertFalse(report["result"]["ever_associated"])
        self.assertEqual(self.gimbal.pose[1], 2048)

    def test_second_sweep_waits_for_telemetry(self):
        pending = set()

        def sample():
            report = json.loads(self.path.read_text())
            position = self.gimbal.pose[1]
            if report["acquisition_pass"] == 1:
                raise PeerNotAssociated()
            if position not in pending:
                pending.add(position)
                raise PeerTelemetryPending()
            score = -40 - abs(position - 2100) / 8
            return dict(ap_rx_dbm=score + 2, station_rx_dbm=score)

        report = self.scan(sample)
        self.assertEqual(report["acquisition_pass"], 2)
        self.assertLessEqual(report["first_peer_seen_elapsed_s"], report["first_associated_elapsed_s"])
        self.assertEqual(report["result"]["status"], "held_best_measured")
        self.assertTrue(report["result"]["peak_bracketed"])

    def test_resume_skips_completed_points(self):
        key = {}

        def sample():
            report = json.loads(self.path.read_text())
            target = report["pending"]["target"]
            if not key and len(report["points"]) == 3:
                key["interrupted"] = target
            if key.get("interrupted") == target:
                raise TimeoutError()
            raise PeerNotAssociated()

        with self.assertRaisesRegex(RuntimeError, "Wired AP management lost"):
            self.scan(sample, center=2048)
        partial = json.loads(self.path.read_text())
        pending = partial["pending"]
        key.clear()

        def disconnected():
            raise PeerNotAssociated()

        self.gimbal.pose[2] += 40
        with self.assertRaisesRegex(ValueError, "outside the interrupted move"):
            self.scan(disconnected, resume=True)
        self.gimbal.pose[2] = pending["fixed_axis"]
        finished = self.scan(disconnected, resume=True)
        self.assertEqual(finished["points"][:3], partial["points"])
        self.assertEqual(len(finished["points"]), 2 * len(finished["acquisition_targets"]) + 1)
        self.assertEqual(len(finished["resumed_at"]), 1)

    def test_separated_peaks_are_compared(self):
        def sample():
            angle = self.gimbal.pose[1]
            score = max(-42 - abs(angle-1910)/7, -36 - abs(angle-2175)/9)
            return dict(ap_rx_dbm=score + 2, station_rx_dbm=score)

        report = self.scan(sample)
        self.assertGreaterEqual(len(report["candidate_seeds"]), 2)
        self.assertLess(abs(self.gimbal.pose[1]-2175), 18)


if __name__ == "__main__":
    unittest.main()
