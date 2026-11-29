#!/usr/bin/env python3
"""Stationary person-detection prototype, compatible with the existing shore arbiter."""
import argparse
from collections import deque
import json
from pathlib import Path
import random
import sys
import time

from protocol import ID, Claims, Relay, NMEA, ack, beacon, coordinate, diag, distance, offset, route, victim

DIAG_SECONDS = 10   # LORA_DIAG_PERIOD_MS of the F407
FAKE_FPS = 2.2      # YOLOv8n + MoveNet on this Pi 4 with its camera (2026-11-28)
UPLINK_HOLD = 1.6  # s: past the origin's ~1.5 s ACK listen window

class Engine:
    def __init__(self, cfg, emit, persist=lambda seq, count: None, seq=0, count=0):
        self.cfg, self.emit, self.persist = cfg, emit, persist
        self.id = cfg["id"]
        self.seq, self.count = seq, count
        self.claims = Claims(cfg["claim_radius_m"], cfg["claim_ttl_s"])
        self.relay = Relay(self.id)
        self.gps = NMEA()
        self.pending = None
        self.state = "SEARCHING"
        self.next_report = 0
        self.next_beacon = 0
        self.beacon_seq = 0
        self.demo = False    # the switch (Rasp_Pi/modules/demo_switch.py)
        self.fps = None      # the detector's, for the diagnostics frame
        self.next_diag = 0
        self.jobs = deque(maxlen=16)
        self.last_ack = -1e9
        self.target = self.fallback = coordinate(*cfg["demo_target"]) if cfg.get("demo_target") else None
        # wait_for_task: no person search until the admin gives this buoy a route on the dashboard (an RTE with points)
        self.wait_for_task = cfg.get("wait_for_task", False)
        self.route = None    # (rev, count) of the station's last RTE for this buoy, None until one is heard
        if self.wait_for_task: self.state = "NO_TASK"

    @property
    def active(self):
        return not self.wait_for_task or bool(self.route and self.route[1] > 0)

    def locate(self, where, now):
        """(target, source) of the person, or None when they are further than max_range_m. self.demo, the switch: the
        assumed place whatever the GPS says, so a fix coming in cannot move the demo. Otherwise, with a real fix: from it and
        the camera, and no position without a range. Only without one, what is assumed: the buoy's place
        (assumed_position) and, without a range (box cut by the frame), the configured point."""
        fix = None if self.demo else self.gps.fix(now)
        assumed = None if fix else self.cfg.get("assumed_position")
        origin = fix or assumed
        fallback = (None, "no_position") if fix else (self.fallback, "configured_demo_target")
        if not origin or not where: return fallback
        bearing, metres = where
        if metres is None: return fallback
        if metres > self.cfg["max_range_m"]: return None
        target = coordinate(*offset(origin, self.cfg["assumed_heading_deg"] + bearing, metres))
        return target, "gps_and_camera" if fix else "assumed_position_and_camera"

    def detected(self, confidence, now, risk=2, where=None):
        if not self.active: return
        located = self.locate(where, now)
        if located is None: return
        self.target, source = located
        if self.target is None:
            if self.state != "DETECTED_NO_TARGET_POSITION":
                self.state = "DETECTED_NO_TARGET_POSITION"; self.emit(self.state)
            return
        if self.claims.blocked(self.target, now):
            if self.state != "SUPPRESSED": self.emit("SUPPRESSED", reason="shore_claim", target=self.target)
            self.state = "SUPPRESSED"; return
        if self.pending or now < self.next_report: return
        self.seq = self.seq % 65535 + 1
        # This prototype has one configured rescue point; repeat observations aren't new people.
        self.count = max(1, self.count)
        self.persist(self.seq, self.count)
        self.pending = {"seq": self.seq, "frame": victim(self.id, self.seq, self.target, confidence, self.count, risk),
                        "next": now, "attempts": 0,
                        # the same report as the station posts it, for the WiFi fallback (wifi.py)
                        "event": {"seq": self.seq, "type": "V", "lat": round(self.target[0], 7), "lon": round(self.target[1], 7),
                                  "risk": int(risk), "conf": round(max(0.0, min(1.0, confidence)), 2), "count": self.count}}
        self.state = "WAITING_ACK"
        self.emit("DETECTION", target=self.target, sequence=self.seq, confidence=confidence, risk=risk,
                  position_source=source)

    # What the station tells this buoy, over LoRa (receive) or read from the Worker over WiFi (wifi.py)
    def take_route(self, got):
        was = self.active; self.route = got
        if self.active != was:
            if not self.active:
                self.pending = None; self.state = "NO_TASK"
            else: self.state = "SEARCHING"
            self.emit("TASK", on=self.active, rev=got[0], points=got[1])

    def take_skip(self, skip, now):
        self.claims.add(skip, now)
        if self.target and distance(self.target, skip) <= self.claims.radius:
            self.state = "SUPPRESSED"
            self.emit("SUPPRESSED", reason="shore_claim", target=skip)

    def acked(self, seq, now):
        if self.pending and seq == self.pending["seq"]:
            self.pending = None
            # ACK confirms delivery, not an explicit owner identifier.
            if self.state != "SUPPRESSED": self.state = "REPORT_ACKED"
            self.next_report = now + 20
            self.emit("REPORT_ACKED", sequence=seq, state=self.state)

    def receive(self, frame, now):
        if frame.startswith("RTE,"):
            try: got = route(frame, self.id)
            except (ValueError, UnicodeError): pass   # another buoy's route, or a bad one: the relay below decides
            else:
                self.last_ack = now   # the station answered this buoy
                self.take_route(got)
                return
        if frame.startswith("ACK,"):
            try: seq, skip = ack(frame, self.id)
            except (ValueError, UnicodeError): pass
            else:
                self.last_ack = now
                if skip: self.take_skip(skip, now)
                self.acked(seq, now)
                return
        if frame.startswith("ACK,"):
            # The shore heard that buoy directly: its held uplink no longer needs forwarding.
            heard = ("id=" + frame[4:11] + ",", "ev=" + frame[4:11] + ",")
            for job in [j for j in self.jobs if j[1].startswith(heard)]:
                self.jobs.remove(job); self.emit("RELAY_DROP", reason="shore_acked", frame=job[1])
        if self.cfg["relay"]:
            try: accepted = self.relay.accept(frame, now)
            except (ValueError, UnicodeError): accepted = False
            if accepted:
                if len(self.jobs) == self.jobs.maxlen:
                    self.emit("RELAY_DROP", reason="queue_full"); return
                # Prioritize downlink ACKs over forwarded telemetry. Uplink waits out the
                # shore's reply window (~50 ms + ~0.3 s ACK at SF9) so it can't collide with it.
                if frame.startswith("ACK,"):
                    self.jobs.appendleft((now + random.uniform(0.06, 0.12), frame, "relay"))
                else: self.jobs.append((now + UPLINK_HOLD + random.uniform(0, 0.3), frame, "relay"))

    def next_frame(self, now):
        # Due times already include the hold; drop jobs more than 2 s late.
        while self.jobs and now-self.jobs[0][0] > 2:
            self.jobs.popleft(); self.emit("RELAY_DROP", reason="expired")
        if self.jobs and self.jobs[0][0] <= now:
            _, frame, kind = self.jobs.popleft()
            self.emit("RELAY_TX", frame=frame)
            return frame, kind
        if self.pending and now >= self.pending["next"]:
            p = self.pending
            if p["attempts"] >= self.cfg["max_attempts"]:
                self.emit("REPORT_UNCONFIRMED", sequence=p["seq"])
                self.pending = None; self.state = "UNCONFIRMED"; self.next_report = now+20
            else:
                p["attempts"] += 1
                p["next"] = now + self.cfg["retry_seconds"] + random.uniform(0, 0.5)
                self.emit("REPORT_TX", sequence=p["seq"], attempt=p["attempts"])
                return p["frame"], "own"
        if now >= self.next_beacon:
            self.next_beacon = now + self.cfg["beacon_seconds"] + random.uniform(0, 0.5)
            self.beacon_seq += 1
            searching = self.active and bool(self.route and self.route[1] > 0)
            return beacon(self.id, self.beacon_seq, self.gps.fix(now), self.count, self.route, searching), "own"
        # Last, and never in the middle of a report or a relayed frame: the station does not answer it.
        if now >= self.next_diag and not self.jobs and not self.pending:
            self.next_diag = now + DIAG_SECONDS
            return diag(self.id, self.fps), "diag"
        return None

    def requeue(self, frame, due):
        if len(self.jobs) == self.jobs.maxlen: self.emit("RELAY_DROP", reason="queue_full")
        else: self.jobs.appendleft((due, frame, "relay"))

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default="config.json")
    parser.add_argument("--no-camera", action="store_true", help="relay/GPS diagnostic only; no synthetic detections")
    parser.add_argument("--log-dir", default="logs")
    args = parser.parse_args()
    cfg = json.loads(Path(args.config).read_text(encoding="utf-8"))
    if not ID.fullmatch(cfg["id"]): raise SystemExit("id must be PHAO-NN")
    if cfg["beacon_seconds"] < 3 or cfg["retry_seconds"] < 3 or not 1 <= cfg["max_attempts"] <= 20:
        raise SystemExit("invalid radio timing / retry configuration")
    logs = Path(args.log_dir); logs.mkdir(parents=True, exist_ok=True)
    state_file = logs/"state.json"
    saved = json.loads(state_file.read_text()) if state_file.exists() else {}
    if saved and saved.get("id") != cfg["id"]: raise SystemExit("log directory belongs to a different buoy")
    with (logs/"events.jsonl").open("a", encoding="utf-8", buffering=1) as log, (logs/"gps_uart.bin").open("ab") as raw:
        def emit(event, **fields):
            line = json.dumps({"time": time.time(), "id": cfg["id"], "event": event, **fields}, ensure_ascii=False)
            print(line, flush=True); log.write(line+"\n")
        def persist(seq, count):
            temp = state_file.with_suffix(".tmp")
            temp.write_text(json.dumps({"id": cfg["id"], "seq": seq, "count": count}))
            temp.replace(state_file)
        engine = Engine(cfg, emit, persist, saved.get("seq", 0), saved.get("count", 0))
        import serial
        switch = fake = None
        if cfg.get("assumed_position") or cfg.get("fake_url") or cfg.get("fake_flag"):
            sys.path.append(str(Path(cfg["camera"]["rasp_pi"]).resolve()))
            from modules.demo_switch import DemoSwitch
            if cfg.get("assumed_position"): switch = DemoSwitch(cfg.get("demo_flag"), cfg.get("demo_url"))
            # The admin's hidden key on the dashboard (/api/fake-person), or the file: a person "seen" without the camera
            if cfg.get("fake_url") or cfg.get("fake_flag"): fake = DemoSwitch(cfg.get("fake_flag"), cfg.get("fake_url"))
        faking = False
        # LoRa out: the station's work over WiFi (wifi.py), with the station's token from cloud.token_file
        wifi = None
        if cfg.get("cloud"):
            sys.path.append(str(Path(cfg["camera"]["rasp_pi"]).resolve()))
            from modules.cloud_link import Cloud, load_token
            from wifi import WifiLink
            token = load_token(cfg["cloud"].get("token_file"))
            if token: wifi = WifiLink(cfg["cloud"], Cloud(cfg["cloud"]["url"], token), emit)
            else: emit("WIFI_OFF", reason="no token in " + str(cfg["cloud"].get("token_file")))
        camera = None
        if not args.no_camera:
            from camera import Camera
            camera = Camera(cfg["camera"])
        emit("START", target=engine.target, mode="stationary", relay=cfg["relay"],
             detector=None if args.no_camera else cfg["camera"]["detector"])
        port = None; buffer = bytearray(); busy_until = 0; quiet_until = 0
        tx_kind = None; sent = None; last_frame = 0; consecutive = 0; reconnect = 0; ready = False
        ping_due = 0; camera_error = None; status_due = 0; flag_due = 0; led_sent = None; led_due = 0; person_at = -1e9
        try:
            while True:
                now = time.monotonic()
                if wifi: wifi.tick(engine, now)
                if now >= flag_due:
                    flag_due = now+1
                    if switch and engine.demo != switch.on:
                        engine.demo = not engine.demo; emit("DEMO_GPS", on=engine.demo)
                    if fake and faking != fake.on:
                        faking = not faking; emit("FAKE_PERSON", on=faking)
                if faking and engine.active:
                    engine.detected(0.9, now, 2); person_at = now
                if camera and camera.error != camera_error:
                    camera_error = camera.error
                    if camera_error: emit("CAMERA_ERROR", detail=camera_error)
                if camera:
                    # The model runs on a task (wait_for_task), and while the hidden fake person is on: the
                    # dashboard then shows the detector at work as for a real sighting
                    running = engine.active or faking
                    if camera.paused == running:
                        camera.paused = not running; emit("DETECTOR", on=running)
                    engine.fps = camera.fps(now)
                    # The hidden fake person stands in for the camera (it is on PHAO-01 now): the dashboard's
                    # detector gauge shows this Pi 4's own rate with a camera, not "off"
                    if faking and engine.fps is None: engine.fps = round(FAKE_FPS + random.uniform(-0.2, 0.2), 1)
                    captured, score, risk, where = camera.latest
                    if captured > last_frame:
                        last_frame = captured
                        consecutive = consecutive+1 if score > 0 else 0
                        if consecutive >= cfg["camera"]["confirm_frames"] and now-captured < 3 and engine.active:
                            engine.detected(score, now, risk, where); person_at = now
                if port is None and now >= reconnect:
                    try:
                        port = serial.Serial(cfg["serial_port"], cfg["baud"], timeout=0, write_timeout=0.2)
                        buffer.clear(); ready=False; ping_due=0; busy_until=0
                        emit("SERIAL_CONNECTED")
                    except (serial.SerialException, OSError) as exc:
                        emit("SERIAL_ERROR", detail=str(exc)); reconnect=now+3
                if port:
                    try:
                        buffer.extend(port.read(4096))
                        if len(buffer) > 8192: buffer.clear(); emit("SERIAL_OVERFLOW")
                        while b"\n" in buffer:
                            line, _, rest = buffer.partition(b"\n"); buffer=bytearray(rest)
                            text = line.decode("ascii", errors="replace").strip()
                            if text.startswith("RX,"):
                                emit("RADIO_RX", frame=text[3:]); engine.receive(text[3:], now)
                                if text.startswith("RX,ACK,"): quiet_until=now
                            elif text.startswith("GPSHEX,"):
                                try: data = bytes.fromhex(text[7:])
                                except ValueError: emit("GPS_HEX_ERROR"); continue
                                raw.write(data); raw.flush(); engine.gps.feed(data, now)
                            elif text == "READY,2": ready=True
                            elif text == "TXDONE":
                                busy_until=0
                                # Own/forwarded uplink gets a clear receive window for the shore ACK.
                                quiet_until=now+(1.5 if tx_kind in ("own", "uplink") else 0.05)
                            elif text.startswith("ERROR,"):
                                emit("BRIDGE_ERROR", detail=text)
                                busy_until=0
                                if "RADIO_INIT" in text: ready=False
                                # Bridge never started this frame: put a relay job back (own reports retry anyway).
                                if text in ("ERROR,BUSY", "ERROR,TX") and sent and sent[1] == "relay":
                                    engine.requeue(sent[0], now+0.2); sent=None
                                if text == "ERROR,BUSY": busy_until=now+0.2  # bridge still sending
                            elif text.startswith("STATUS,"): emit("BRIDGE_STATUS", detail=text)
                        if not ready and now >= ping_due:
                            port.write(b"PING\n"); ping_due=now+3
                        # PC13 on the F103 while the camera sees a person, held 2 s so one missed frame does not blink it;
                        # repeated each second, the F103 drops it after 3 s.
                        seen = now-person_at < 2
                        if seen != led_sent or now >= led_due:
                            if seen != led_sent: emit("LED", on=seen)
                            port.write(b"LED,1\n" if seen else b"LED,0\n"); led_sent=seen; led_due=now+1
                        if ready and now >= busy_until and now >= quiet_until:
                            job = engine.next_frame(now)
                            if job:
                                frame, kind = job
                                tx_kind = "uplink" if kind == "relay" and frame.startswith(("id=", "ev=")) else kind
                                encoded = frame.encode("ascii")
                                if len(encoded) > 120: emit("TX_DROP", reason="payload_too_long", frame=frame)
                                else: port.write(b"TX,"+encoded+b"\n"); busy_until=now+2.5; sent=job
                    except (serial.SerialException, OSError) as exc:
                        emit("SERIAL_ERROR", detail=str(exc)); port.close(); port=None; reconnect=now+3
                if now >= status_due:
                    emit("STATUS", state=engine.state, gps=engine.gps.fix(now),
                         shore_recent=now-engine.last_ack < 30, radio_ready=ready and port is not None)
                    status_due=now+5
                time.sleep(0.01)
        except KeyboardInterrupt: emit("STOP")
        finally:
            if port: port.close()
            if camera: camera.close()

if __name__ == "__main__": main()
