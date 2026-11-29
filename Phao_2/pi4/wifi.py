"""PHAO 2 over WiFi while its LoRa is out (2026-11-28): the Pi does the shore station's work for itself.

No ACK from the station over LoRa for after_s (15 s, before the Worker calls the buoy lost at 30 s): the beacon,
the diagnostics and a waiting report go to the Worker (Rasp_Pi/modules/cloud_link.py, marked "via": "wifi", so
the dashboard shows the buoy as ever), and what the station would have sent is read from the downlink: the route
(the task) and the people another boat looks after. A report the Worker took counts as ACKed. The radio keeps
trying all along; one LoRa ACK and the station has the buoy again. The internet calls run in a thread of their
own: the radio loop only hands them over and takes the answers (tick).
"""
import queue
import threading
import time

from modules.cloud_link import route_for, skips

BEACON_S = 7.3      # the radio's beacon_seconds
DIAG_S = 10.0
POLL_S = 5.0


class WifiLink:
    def __init__(self, cfg, cloud, emit, clock=time.monotonic, start_thread=True):
        self.after_s = float(cfg.get("after_s", 15.0))
        self.cloud, self.emit, self.clock = cloud, emit, clock
        self.active = False
        self.started = clock()
        self.jobs = queue.Queue(maxsize=50)
        self.answers = queue.Queue()
        self.due = {"beacon": 0.0, "diag": 0.0, "poll": 0.0, "report": 0.0}
        self.beacon_seq = 0
        self.error_at = -60.0
        if start_thread:
            threading.Thread(target=self.run, name="wifi", daemon=True).start()

    # -- the internet, in its own thread -------------------------------------------------------
    def run(self):
        while True:
            self.answers.put(self.do(*self.jobs.get()))

    def do(self, kind, body):
        try:
            reply = self.cloud.downlink() if kind == "poll" else self.cloud.post(body)
            return kind, body, reply
        except Exception as exc:   # no internet, a refusal: the next round tries again
            if self.clock() - self.error_at >= 60:
                self.error_at = self.clock(); self.emit("WIFI_ERROR", detail=str(exc)[:120])
            return kind, body, None

    def send(self, kind, body=None):
        try: self.jobs.put_nowait((kind, body))
        except queue.Full: pass

    # -- the radio loop, every round -----------------------------------------------------------
    def tick(self, engine, now):
        silent = now - max(engine.last_ack, self.started) > self.after_s
        if silent != self.active:
            self.active = silent
            self.due = dict.fromkeys(self.due, now)
            self.emit("WIFI_FALLBACK", on=silent)
        while not self.answers.empty():
            kind, body, reply = self.answers.get_nowait()
            if reply is None or not self.active:
                continue
            if kind == "poll":
                self.apply(engine, reply, now)
            elif kind == "report":
                engine.acked(body["event"]["seq"], now)
        if not self.active:
            return
        if now >= self.due["beacon"]:
            self.due["beacon"] = now + BEACON_S
            self.send("post", self.beacon(engine, now))
        if now >= self.due["diag"]:
            self.due["diag"] = now + DIAG_S
            diag = {"reason": "stationary", "wp": 0, "wp_total": 0, "arm": 1, "drive": 1, "i2c": 0, "imu": 0}
            if engine.fps is not None: diag["fps"] = round(engine.fps, 1)
            self.send("post", {"id": engine.id, "diag": diag})
        if engine.pending and now >= self.due["report"]:
            self.due["report"] = now + engine.cfg["retry_seconds"]
            self.send("report", {"id": engine.id, "event": engine.pending["event"]})
        if now >= self.due["poll"]:
            self.due["poll"] = now + POLL_S
            self.send("poll")

    def beacon(self, engine, now):
        """protocol.beacon as the station posts it: no IMU (all 0, i=0), mode A while searching on a task."""
        self.beacon_seq += 1
        pos = engine.gps.fix(now)
        searching = engine.active and bool(engine.route and engine.route[1] > 0)
        body = {"id": engine.id, "fix": 1 if pos else 0, "raw": "", "roll": 0, "pitch": 0, "yaw": 0, "target_yaw": -1,
                "mode": "A" if searching else "S", "imu_ok": 0, "calib": 0, "seq": self.beacon_seq, "victims": engine.count}
        if pos: body.update(lat=round(pos[0], 7), lon=round(pos[1], 7))
        if engine.route: body["route"] = {"rev": engine.route[0], "have": engine.route[1], "pi": 1}
        return body

    def apply(self, engine, data, now):
        route = route_for(data, engine.id)
        if route is not None and (engine.route is None or engine.route[0] != route[0]):
            self.emit("WIFI_ROUTE", rev=route[0], points=len(route[2]))
            engine.take_route((route[0], len(route[2])))
        for skip in skips(data, engine.id):
            engine.take_skip(skip, now)
