import json
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"pi4"))
sys.path.insert(0, str(ROOT.parent/"Rasp_Pi"))
from main import Engine
from wifi import WifiLink


def config():
    c = json.loads((ROOT/"pi4/config.example.json").read_text())
    c["demo_target"] = [10.8835, 106.7961]
    c["wait_for_task"] = True
    return c


class FakeCloud:
    def __init__(self, data=None):
        self.posted, self.data = [], data or {}

    def post(self, body):
        self.posted.append(body); return {"ok": True}

    def downlink(self):
        return self.data


class WifiFallbackTest(unittest.TestCase):
    def setUp(self):
        self.events = []
        self.engine = Engine(config(), lambda event, **kw: self.events.append((event, kw)))
        self.cloud = FakeCloud({"routes": [{"rev": 66, "id": "PHAO-02", "loop": False, "pts": [[10.88, 106.79], [10.881, 106.79]]}],
                                "claims": [[10.8835, 106.7961, "PHAO-01", 1]]})
        self.wifi = WifiLink({"after_s": 15}, self.cloud, lambda event, **kw: self.events.append((event, kw)),
                             clock=lambda: 0.0, start_thread=False)

    def round(self, now):
        """One radio-loop round, with the internet thread's work done at once."""
        self.wifi.tick(self.engine, now)
        while not self.wifi.jobs.empty():
            self.wifi.answers.put(self.wifi.do(*self.wifi.jobs.get()))
        self.wifi.tick(self.engine, now)

    def test_with_lora_acks_nothing_goes_over_wifi(self):
        self.engine.last_ack = 10.0
        self.round(20.0)
        self.assertFalse(self.wifi.active)
        self.assertEqual(self.cloud.posted, [])

    def test_lora_silent_the_task_comes_over_wifi_and_the_beacon_goes_up(self):
        self.round(16.0)
        self.assertTrue(self.wifi.active)
        self.assertEqual(self.engine.route, (66, 2))
        self.assertTrue(self.engine.active)
        self.assertIn(("WIFI_FALLBACK", {"on": True}), self.events)
        beacon = next(b for b in self.cloud.posted if "yaw" in b)
        self.assertEqual((beacon["id"], beacon["imu_ok"], beacon["target_yaw"]), ("PHAO-02", 0, -1))
        self.assertTrue(any("diag" in b for b in self.cloud.posted))
        # The next beacon says the route is in, and the buoy on its task
        self.round(16.0 + 7.4)
        beacon = [b for b in self.cloud.posted if "yaw" in b][-1]
        self.assertEqual((beacon["route"], beacon["mode"]), ({"rev": 66, "have": 2, "pi": 1}, "A"))

    def test_a_report_the_worker_took_counts_as_acked_and_a_claim_suppresses(self):
        self.engine.take_route((66, 2))
        self.engine.detected(0.8, 16.0)
        self.assertIsNotNone(self.engine.pending)
        self.round(16.0)
        sent = next(b for b in self.cloud.posted if "event" in b)
        self.assertEqual((sent["event"]["type"], sent["event"]["risk"]), ("V", 2))
        self.assertIsNone(self.engine.pending)
        self.assertEqual(self.engine.state, "SUPPRESSED")   # PHAO-01 already looks after them (the downlink's claims)

    def test_a_lora_ack_brings_the_station_back(self):
        self.round(16.0)
        self.engine.last_ack = 17.0
        self.round(18.0)
        self.assertFalse(self.wifi.active)


if __name__ == "__main__":
    unittest.main()
