"""PHAO-01 over WiFi while its LoRa is out (2026-11-28): the Pi does the shore station's work for itself.

The F407 tells the Pi once a second ($LNK) how long ago the station was last heard. Silent past after_s (15 s,
before the Worker calls the buoy lost at 30 s) the Pi posts its own beacon, diagnostics and people to the Worker
(modules/cloud_link.py) and reads from the downlink what the station would have sent: its route, the STOP and the
call home, its parking spot, the people another boat looks after. The station heard again within back_s, the
F407's $LNK rules once more. The LoRa side keeps running all along; only the log says which way is in use.
Not over WiFi: the lights (the F407 drives them) and formations (the leader's place comes over LoRa).
"""
from __future__ import annotations

import logging
import random
import threading
from collections import deque
from typing import Callable

from modules.cloud_link import Cloud, commands, route_for, skips
from modules.lora_route import LoraRoute
from modules.state_store import StateStore

BEACON_S = 5.0     # LORA_BEACON_PERIOD_MS
DIAG_S = 10.0
POLL_S = 5.0       # DOWNLINK_POLL_MS
ERROR_LOG_S = 60.0
LOST_S = 60.0      # SHORE_LINK_TIMEOUT_MS: neither LoRa nor the Worker this long, the boat goes home as before


def beacon_json(buoy: str, snap, status: dict, seq: int) -> dict:
    """The buoy's beacon as the station posts it (cloud/src/telemetry.js sanitizeBuoy). status: what main.py knows of
    the boat (mode, target_yaw, route_rev, route_n, hold)."""
    body = {"id": buoy, "fix": 1 if snap.gps.fix >= 2 else 0, "raw": "",
            "roll": round(max(-180.0, min(180.0, snap.imu.roll_deg)), 1),
            "pitch": round(max(-90.0, min(90.0, snap.imu.pitch_deg)), 1),
            "yaw": round(snap.imu.yaw_deg % 360.0, 1) % 360.0,
            "target_yaw": status.get("target_yaw", -1), "mode": status.get("mode", "S"),
            "imu_ok": 1 if snap.imu.imu_ok else 0, "calib": max(0, min(3, int(snap.imu.mag_calib))), "seq": seq,
            "hold": 1 if status.get("hold") else 0}
    if body["fix"]:
        body.update(lat=round(snap.gps.lat_deg, 7), lon=round(snap.gps.lon_deg, 7),
                    course=round(snap.gps.course_deg % 360.0, 1), speed=round(max(0.0, snap.gps.speed_mps), 2))
    if status.get("route_rev"):
        body["route"] = {"rev": status["route_rev"], "have": status.get("route_n", 0), "pi": 1}
    return body


class WifiFallback(threading.Thread):
    def __init__(self, cfg: dict, buoy: str, state: StateStore, stop_event: threading.Event,
                 status: Callable[[], dict], cloud: Cloud, clock: Callable[[], float]) -> None:
        super().__init__(name="wifi-fallback", daemon=True)
        self.buoy, self.state, self.stop_event, self.status, self.cloud, self.clock = buoy, state, stop_event, status, cloud, clock
        self.after_s, self.back_s = float(cfg.get("after_s", 15.0)), float(cfg.get("back_s", 5.0))
        self.active = False
        self.route: LoraRoute | None = None   # the newest route read from the downlink; main.py takes it as uart.lora_route
        self._lock = threading.Lock()
        self._events: deque[dict] = deque(maxlen=20)
        self._seq = 0
        self._event_seq = random.randint(20000, 60000)   # apart from the F407's own event numbers
        self._born = clock()
        self._lnk_at = clock()          # the F407's last $LNK
        self._due = {"beacon": 0.0, "diag": 0.0, "poll": 0.0}
        self._error_at = -ERROR_LOG_S
        self._ok_at = clock()          # the Worker last answered
        self.log = logging.getLogger(__name__)

    # -- the F407's $LNK, once a second (modules/uart_comm.py on_link) --------------------------
    def lora_link(self, shore_ok: bool, heard_ago_s: float, home, hold: bool, ret: bool) -> None:
        now = self._lnk_at = self.clock()
        silent = heard_ago_s > self.after_s or (heard_ago_s < 0 and now - self._born > self.after_s)
        heard = 0 <= heard_ago_s <= self.back_s
        if not self.active and silent:
            self.switch_on(now, "the shore station not heard over LoRa for "
                                + ("ever" if heard_ago_s < 0 else f"{heard_ago_s:.0f} s"))
        elif self.active and heard:
            self.active = False
            self.log.warning("WiFi fallback off: the shore station heard over LoRa again")
        # Over WiFi the downlink keeps the link; with the Worker out of reach too the F407's word stands again
        if not self.active or now - self._ok_at > LOST_S:
            self.state.update_link(shore_ok, heard_ago_s, home, hold, ret)

    def switch_on(self, now: float, why: str) -> None:
        self.active, self._ok_at = True, now
        self._due = dict.fromkeys(self._due, now)
        self.log.warning("WiFi fallback on: %s", why)

    def check_f407(self, now: float) -> None:
        """No $LNK at all for after_s (the F407 silent, hung or unplugged, 2026-11-28): its LoRa is out too."""
        if not self.active and now - self._lnk_at > self.after_s:
            self.switch_on(now, f"no $LNK from the F407 for {now - self._lnk_at:.0f} s")

    def report(self, lat: float, lon: float, confidence: float, risk: int) -> None:
        """A person reported to the F407 ($TXD): also to the Worker while LoRa is out."""
        if not self.active:
            return
        self._event_seq = self._event_seq % 65535 + 1
        at = (lat, lon) != (0.0, 0.0)
        with self._lock:
            self._events.append({"id": self.buoy, "event": {"seq": self._event_seq, "type": "V",
                                 "lat": round(lat, 7) if at else None, "lon": round(lon, 7) if at else None,
                                 "risk": int(risk), "conf": round(max(0.0, min(1.0, confidence)), 2)}})

    # -- the thread ----------------------------------------------------------------------------
    def run(self) -> None:
        while not self.stop_event.wait(0.5):
            self.check_f407(self.clock())
            if self.active:
                try:
                    self.step(self.clock())
                except Exception as exc:   # no internet, a refusal: LoRa may come back, try again
                    if self.clock() - self._error_at >= ERROR_LOG_S:
                        self._error_at = self.clock()
                        self.log.warning("WiFi fallback: the Worker not reached: %s", exc)

    def step(self, now: float) -> None:
        with self._lock:
            events = list(self._events)
        for body in events:
            self.cloud.post(body)
            with self._lock:
                self._events.popleft()
        status = self.status()
        if now >= self._due["beacon"]:
            self._due["beacon"] = now + BEACON_S
            self._seq += 1
            self.cloud.post(beacon_json(self.buoy, self.state.snapshot(), status, self._seq))
        if now >= self._due["diag"]:
            self._due["diag"] = now + DIAG_S
            diag = {k: status[k] for k in ("reason", "wp", "wp_total", "mission", "fps") if status.get(k) is not None}
            self.cloud.post({"id": self.buoy, "diag": diag})
        if now >= self._due["poll"]:
            self._due["poll"] = now + POLL_S
            self.apply(self.cloud.downlink())
            self._ok_at = now

    def apply(self, data: dict) -> None:
        """What the station would have sent this buoy over LoRa."""
        route = route_for(data, self.buoy)
        if route is not None and (self.route is None or self.route.rev != route[0]):
            self.route = LoraRoute(route[0], route[1], route[2])
            self.log.warning("route rev %d from the dashboard over WiFi: %d points", route[0], len(route[2]))
        hold, ret, home = commands(data, self.buoy)
        self.state.update_link(True, 0.0, home, hold, ret)
        for lat, lon in skips(data, self.buoy):
            self.state.update_skip(lat, lon)
