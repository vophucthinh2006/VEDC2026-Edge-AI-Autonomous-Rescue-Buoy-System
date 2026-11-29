import threading
import unittest

from modules.cloud_link import commands, route_for, skips
from modules.state_store import StateStore
from modules.wifi_fallback import WifiFallback, beacon_json

DOWNLINK = {
    "rev": 0,
    "routes": [{"rev": 41, "id": "PHAO-02", "loop": False, "pts": [[15.97, 108.25]]},
               {"rev": 42, "id": "PHAO-01", "loop": True, "pts": [[15.9749, 108.2514], [15.9751, 108.2516]]}],
    "hold": {"PHAO-01": 1}, "ret": {"PHAO-01": 0, "PHAO-02": 1},
    "home": {"PHAO-01": [15.974936, 108.251483]},
    # [lat, lon, owner, code]: claimed by PHAO-02, by PHAO-01 itself, rescued (its own), let go
    "claims": [[15.9750, 108.2515, "PHAO-02", 1], [15.9752, 108.2517, "PHAO-01", 1],
               [15.9753, 108.2518, "PHAO-01", 2], [15.9754, 108.2519, "", 0]],
}


class DownlinkTest(unittest.TestCase):
    def test_the_route_waiting_for_this_buoy(self):
        self.assertEqual(route_for(DOWNLINK, "PHAO-01"), (42, True, ((15.9749, 108.2514), (15.9751, 108.2516))))
        self.assertIsNone(route_for(DOWNLINK, "PHAO-03"))

    def test_its_commands_and_parking_spot(self):
        self.assertEqual(commands(DOWNLINK, "PHAO-01"), (True, False, (15.974936, 108.251483)))
        self.assertEqual(commands(DOWNLINK, "PHAO-02"), (False, True, None))

    def test_left_alone_as_the_station_says_another_boats_and_the_rescued(self):
        self.assertEqual(skips(DOWNLINK, "PHAO-01"), [(15.9750, 108.2515), (15.9753, 108.2518)])


class FakeCloud:
    def __init__(self, data=None):
        self.posted, self.data = [], data or DOWNLINK

    def post(self, body):
        self.posted.append(body)
        return {"ok": True}

    def downlink(self):
        return self.data


class WifiFallbackTest(unittest.TestCase):
    def setUp(self):
        self.now = 0.0
        self.state = StateStore()
        self.cloud = FakeCloud()
        self.status = {"mode": "A", "target_yaw": 63.0, "reason": "assumed_gps", "wp": 1, "wp_total": 3, "mission": "P",
                       "route_rev": 40, "route_n": 3, "hold": False}
        self.wifi = WifiFallback({"after_s": 15, "back_s": 5}, "PHAO-01", self.state, threading.Event(),
                                 lambda: self.status, self.cloud, lambda: self.now)

    def link(self, t, heard_ago, shore_ok=True):
        self.now = t
        self.wifi.lora_link(shore_ok, heard_ago, None, False, False)

    def test_lora_heard_the_f407_rules_and_nothing_goes_over_wifi(self):
        self.link(1.0, 2.0)
        self.assertFalse(self.wifi.active)
        self.assertEqual(self.state.snapshot().link.heard_ago_s, 2.0)

    def test_silent_past_after_s_the_pi_posts_and_obeys_the_downlink(self):
        self.link(20.0, 16.0)
        self.assertTrue(self.wifi.active)
        self.wifi.report(15.9750, 108.2515, 0.8, 2)
        self.wifi.step(20.0)
        kinds = [("event" in b, "diag" in b, "yaw" in b) for b in self.cloud.posted]
        self.assertEqual(kinds, [(True, False, False), (False, False, True), (False, True, False)])
        self.assertEqual(self.cloud.posted[0]["event"]["type"], "V")
        self.assertEqual(self.cloud.posted[1]["route"], {"rev": 40, "have": 3, "pi": 1})
        self.assertEqual(self.wifi.route.rev, 42)
        snap = self.state.snapshot()
        self.assertTrue(snap.link.shore_ok and snap.link.hold)
        self.assertEqual(len(snap.skips), 2)
        # The F407 still calls the shore lost: over WiFi that is not the boat's link
        self.link(70.0, 66.0, shore_ok=False)
        self.assertTrue(self.state.snapshot().link.shore_ok)

    def test_heard_again_over_lora_it_goes_back(self):
        self.link(20.0, 16.0)
        self.link(30.0, 1.0)
        self.assertFalse(self.wifi.active)
        self.wifi.report(15.0, 108.0, 0.8, 2)
        self.assertEqual(len(self.wifi._events), 0)

    def test_neither_lora_nor_the_worker_the_boat_goes_home_as_before(self):
        self.link(20.0, 16.0)
        self.link(85.0, 81.0, shore_ok=False)      # no downlink answered since 20 s
        self.assertFalse(self.state.snapshot().link.shore_ok)

    def test_the_f407_silent_altogether_it_goes_over_wifi_too(self):
        self.now = 10.0
        self.wifi.check_f407(self.now)
        self.assertFalse(self.wifi.active)
        self.now = 16.0
        self.wifi.check_f407(self.now)
        self.assertTrue(self.wifi.active)

    def test_the_beacon_is_what_the_worker_takes_from_the_station(self):
        self.state.update_imu(2.5, -1.0, 359.97, True, False, 3)
        self.state.update_gps(15.9749, 108.2514, 3, 0.9, 0.4, 90.0)
        body = beacon_json("PHAO-01", self.state.snapshot(), self.status, 7)
        self.assertEqual((body["fix"], body["lat"], body["mode"], body["target_yaw"], body["seq"]), (1, 15.9749, "A", 63.0, 7))
        self.assertLess(body["yaw"], 360.0)
        nofix = beacon_json("PHAO-01", StateStore().snapshot(), {}, 1)
        self.assertEqual((nofix["fix"], nofix["target_yaw"], nofix["mode"]), (0, -1, "S"))
        self.assertNotIn("lat", nofix)


if __name__ == "__main__":
    unittest.main()
