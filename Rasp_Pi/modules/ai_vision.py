"""TFLite person detection and safe camera-to-LiDAR target lock.

camera.model picks the detector: yolo_movenet (the team's YOLOv8n + MoveNet, modules/edge_model.py)
or ssd (the earlier COCO SSD MobileNet v1, models/detect.tflite). Each person carries a risk level
(edge_model.risk_level; MEDIUM with the SSD, which reads no pose). People on a boat are SAFE: they
go to the rescue logic to be reported, but the camera never follows them."""
from __future__ import annotations

import logging
import threading
from collections import deque
from dataclasses import dataclass
from pathlib import Path
from math import atan, cos, degrees, exp, radians, tan
from time import monotonic, sleep, strftime
from typing import Callable

import cv2
import numpy as np

from modules.edge_model import EDGES, MEDIUM, RISK_COLOURS, RISK_NAMES, SAFE
from modules.perception import (SweepPattern, associate_person, box_bottom_elevation_deg, estimate_distance_bbox, make_scan,
                                standing_score, track_pan)
from modules.state_store import HumanTarget, StateStore
from utils.geometry import bearing_deg, signed_angle_deg

IDLE_FRAME_S = 0.2   # detector off (no route): a frame this often for the viewer, nothing else
RATE_LOG_S = 30.0    # the detector's frames a second go to the log this often
FPS_WINDOW_S = 10.0  # VisionWorker.fps counts the frames of this last stretch


@dataclass(frozen=True)
class PersonDetection:
    bearing_cam_deg: float   # from the camera axis, positive right
    confidence: float
    box_height_frac: float   # bigger box = nearer person
    cropped: bool            # box touches the frame top or bottom: height understates the person
    box: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)  # ymin, xmin, ymax, xmax, 0..1; for drawing
    in_water: bool | None = None   # yolo_movenet: lower body hidden (pose); None without a pose
    keypoints: tuple[tuple[float, float, float], ...] = ()   # yolo_movenet: x, y (0..1 of the frame), score
    near_camera: bool = False      # yolo_movenet: box on the bottom edge, so not in the water (NEAR_CAMERA_SAFE)
    risk: int = MEDIUM             # edge_model SAFE .. CRITICAL
    on_boat: bool = False          # yolo_movenet: inside a boat's box (risk SAFE)
    elevation_cam_deg: float = 0.0  # box centre above the camera axis, positive up


def source_needs_box(camera: dict) -> bool:
    """Whether the range can come from the box height (everything but distance_source: lidar)."""
    return camera["distance_source"] != "lidar"


class CameraReader:
    """Frames from a capture that may drop off the bus. No frame for lost_s: one warning, the capture
    is released and reopened every lost_s until frames come again. open_capture returns an opened
    capture or None."""

    def __init__(self, open_capture: Callable[[], object | None], name: str, lost_s: float, log: logging.Logger,
                 clock: Callable[[], float] = monotonic, pause: Callable[[float], None] = sleep) -> None:
        self._open, self._name, self._lost_s, self._log = open_capture, name, lost_s, log
        self._clock, self._pause = clock, pause
        self._cap = None
        self._next_open = 0.0
        self._last_frame = clock()
        self._lost_since: float | None = None

    def read(self) -> np.ndarray | None:
        now = self._clock()
        if self._cap is None:
            if now < self._next_open:
                self._pause(0.2)
                return None
            self._cap = self._open()
            self._next_open = now + self._lost_s
            if self._cap is None:
                self._mark_lost(now, "cannot open")
                return None
            self._last_frame = now
        ok, frame = self._cap.read()
        if not ok:
            if now - self._last_frame > self._lost_s:
                self._cap.release()
                self._cap = None
                self._next_open = now + self._lost_s
                self._mark_lost(now, f"no frame for {now - self._last_frame:.0f} s from")
            else:
                self._pause(0.05)
            return None
        self._last_frame = now
        if self._lost_since is not None:
            self._log.warning("camera %s back after %.0f s", self._name, now - self._lost_since)
            self._lost_since = None
        return frame

    def _mark_lost(self, now: float, what: str) -> None:
        if self._lost_since is None:
            self._lost_since = now
            self._log.warning("%s camera %s: reopening every %.0f s", what, self._name, self._lost_s)

    def release(self) -> None:
        if self._cap is not None:
            self._cap.release()
            self._cap = None


class VisionWorker(threading.Thread):
    def __init__(self, camera: dict, state: StateStore, stop_event: threading.Event, on_confirmed: Callable[[HumanTarget], None], send_pan: Callable[[float], None], standoff_m: float,
                 sweep_allowed: Callable[[], bool] | None = None, detect_allowed: Callable[[], bool] | None = None,
                 tilt: bool = False) -> None:
        """sweep_allowed: whether the mission wants the search sweep now (main.py: not while the
        STM32 boat stands still without a route); None: always, as far as the autopilot's mode goes.
        detect_allowed: whether to run the detector at all (main.py: the same); while it is not, the
        camera only feeds the viewer, a few frames a second, and looks ahead. None: always.
        tilt: the camera is on a pan-tilt gimbal (main.py, STM32 boat): send_pan(pan, tilt) then, the
        sweep may be a RasterSweep and the tilt follows the person too. Without it the tilt is 0 and
        send_pan(pan) as before."""
        super().__init__(name="vision", daemon=True)
        self.c = camera
        self.state, self.stop, self.on_confirmed = state, stop_event, on_confirmed
        self.send_pan, self.standoff_m = send_pan, standoff_m
        self._sweep_allowed = sweep_allowed or (lambda: True)
        self._detect_allowed = detect_allowed or (lambda: True)
        self._detector_on = True
        self.log = logging.getLogger(__name__)
        self._last_seen = 0.0
        self._last_report = 0.0
        self._pan = 0.0          # camera servo angle from the bow, positive right
        self._sent_pan = 0.0
        # Gimbal tilt, positive up (camera.tilt_limit_deg; the F407, App/camera_pan.c, clamps it too).
        self._tilt_on = tilt
        self._tilt_low, self._tilt_high = (float(a) for a in camera.get("tilt_limit_deg", (0.0, 60.0)))
        self._tilt_home = float(camera.get("tilt_home_deg", 10.0)) if tilt else 0.0
        self._tilt = self._sent_tilt = self._tilt_home
        self._sent_at = 0.0
        # (time, pan, tilt) as commanded lately: where the camera looked when a frame was taken is
        # camera.pan_lag_s back (exposure, USB, the servo's travel). Without it every frame before the
        # servo arrives adds the same step again, and the faster the detector the wilder the swing.
        self._looked: deque[tuple[float, float, float]] = deque(maxlen=100)
        self._tracked_at = 0.0
        self._riskier_since: float | None = None   # somebody at a higher risk than the one followed, since
        # Search sweep (camera.scan): only while the autopilot runs the search pattern.
        scan = camera.get("scan") or {}
        self._scan = make_scan(scan)
        self._scan_modes = {str(mode).upper() for mode in scan.get("modes", [])}
        self._scan_always = bool(scan.get("always", False))   # bench: no RC to arm with
        self._scanning = False
        # A smooth sweep goes out at camera.pan_rate_hz from its own thread, not once per detector
        # pass: at 0.8 s a pass the servo would jump 23 deg at a time. The lock keeps that thread and
        # this one from moving the sweep or the pan at the same time.
        self._pan_rate_hz = float(camera.get("pan_rate_hz", 20.0))
        self._pan_lock = threading.RLock()
        # camera.snapshot_dir: a JPEG of the frame each time somebody is in view, at most one per snapshot_cooldown_s.
        self._snapshot_dir = camera.get("snapshot_dir")
        self._last_snapshot = 0.0
        self._last_frame = 0.0
        self._rate_start: float | None = None      # _log_rate: the detector's frames a second
        self._rate_frames, self._rate_busy = 0, 0.0
        self._frame_times: deque[float] = deque(maxlen=400)   # when each detection finished, for fps
        self._ranged_standing: bool | None = None
        self._roof_votes: deque[bool] = deque(maxlen=10)   # on a roof, in the last frames of the person followed
        self._roof_held = False
        self._frame_aspect = 4.0 / 3.0       # width over height, taken from the frames once they come
        # For the live viewer (modules/viewer.py): the last frame read and what was made of the last one looked at.
        self._view_frame: np.ndarray | None = None
        self._view_result: tuple[PersonDetection | None, float, float | None, float] = (None, 0.0, None, 0.0)
        self._view_others: list[tuple[PersonDetection, float | None]] = []
        self._followed_bearing: float | None = None      # from the bow, of the person followed in the last frame
        self._model = None                                # edge_model.EdgeModel for camera.model yolo_movenet
        self._view_ignored: list[tuple[float, float, float, float]] = []   # boxes of people on a boat
        self._view_boats: list[tuple[float, float, float, float]] = []

    @staticmethod
    def _dequantize(value: np.ndarray, detail: dict) -> np.ndarray:
        scale, zero = detail.get("quantization", (0.0, 0))
        return (value.astype(np.float32) - zero) * scale if scale else value.astype(np.float32)

    def _person(self, box: tuple[float, float, float, float], confidence: float, in_water: bool | None = None,
                keypoints: tuple = (), near_camera: bool = False, risk: int = MEDIUM, on_boat: bool = False) -> PersonDetection:
        ymin, xmin, ymax, xmax = box
        bearing = ((xmin + xmax) / 2.0 - 0.5) * float(self.c["horizontal_fov_deg"])
        elevation = (0.5 - (ymin + ymax) / 2.0) * float(self.c["vertical_fov_deg"])
        return PersonDetection(bearing, confidence, max(0.0, ymax - ymin), ymin < 0.02 or ymax > 0.98, box, in_water, keypoints,
                               near_camera, risk, on_boat, elevation)

    def _detect_edge(self, frame: np.ndarray) -> list[PersonDetection]:
        """YOLOv8n + MoveNet. People on a boat stay in, as SAFE: reported, never followed."""
        people, boats = self._model.detect(frame)
        self._view_boats = [b.box for b in boats]
        self._view_ignored = [p.box for p in people if p.on_boat]
        found = [self._person(p.box, p.confidence, p.in_water, p.keypoints, p.near_camera, p.risk, p.on_boat) for p in people]
        return sorted(found, key=lambda d: -d.box_height_frac)

    def _detect(self, interpreter: object, details: list[dict], frame: np.ndarray) -> list[PersonDetection]:
        """Every person in the frame over the confidence threshold, tallest box (nearest) first."""
        if self._model is not None:
            return self._detect_edge(frame)
        input_detail = details[0]
        height, width = int(input_detail["shape"][1]), int(input_detail["shape"][2])
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        resized = cv2.resize(rgb, (width, height))
        if input_detail["dtype"] == np.float32:
            image = (resized.astype(np.float32) - 127.5) / 127.5
        elif input_detail["dtype"] == np.int8:
            image = (resized.astype(np.int16) - 128).astype(np.int8)
        else:
            # uint8 SSD (e.g. coco_ssd_mobilenet_v1 quant): its quantization (1/128, 128) already maps raw 0..255 pixels
            # to -1..1, so feed the pixels as they are.
            image = resized
        image = np.expand_dims(image, axis=0)
        interpreter.set_tensor(input_detail["index"], image)
        interpreter.invoke()
        output_pairs = [(detail, self._dequantize(interpreter.get_tensor(detail["index"])[0], detail)) for detail in details[1:]]
        outputs = [array for _, array in output_pairs]
        # Standard SSD DetectPostProcess output: boxes [N,4], classes [N], scores [N], count [1].
        boxes = next((array for array in outputs if array.ndim == 2 and array.shape[-1] == 4), None)
        vectors = [array for array in outputs if array.ndim == 1 and array.size > 1]
        if boxes is None or len(vectors) < 2:
            self.log.error("unsupported TFLite output layout; adapt ai_vision.py to this model")
            return []
        def named(token: str) -> np.ndarray | None:
            return next((array for detail, array in output_pairs if token in str(detail.get("name", "")).lower()), None)
        scores = named("score")
        classes = named("class")
        # Fallback for unnamed standard SSD graphs: output order is boxes, classes, scores, count.
        if scores is None:
            scores = vectors[1] if len(vectors) >= 2 else vectors[0]
        if classes is None:
            classes = vectors[0] if vectors[0] is not scores else vectors[1]
        found: list[PersonDetection] = []
        for index, score in enumerate(scores[: len(boxes)]):
            if score < self.c["confidence_threshold"] or index >= len(classes) or int(round(float(classes[index]))) != 0:
                continue
            ymin, xmin, ymax, xmax = (float(v) for v in boxes[index][:4])
            found.append(self._person((ymin, xmin, ymax, xmax), float(score)))
        return sorted(found, key=lambda d: -d.box_height_frac)

    def _focus_bearing(self) -> float | None:
        """Bearing from the bow of the person the rescue logic named, if it named one."""
        snap = self.state.snapshot()
        if snap.focus is None or snap.gps.fix < 3:
            return None
        return signed_angle_deg(bearing_deg(snap.gps.lat_deg, snap.gps.lon_deg, *snap.focus) - snap.imu.yaw_deg)

    def _follow(self, detections: list[PersonDetection], pan_deg: float, now: float) -> PersonDetection | None:
        """Which of several people the camera stays on; never one on a boat (SAFE), so None when
        nobody else is in view. The one the rescue logic is going to, if it named one (state
        focus); else the one followed in the last frame, unless somebody at a higher risk came into
        view and kept it follow_switch_s (the risk flickers from frame to frame); else the highest
        risk, nearest first. Missed in a frame, they are waited for (None) detection_hold_s. Without this the tallest box won every frame,
        and with two people equally far the choice, the servo and the position sent to the
        autopilot could change from one frame to the next."""
        candidates = sorted((d for d in detections if d.risk != SAFE), key=lambda d: (-d.risk, -d.box_height_frac))
        if not candidates:
            return None
        focus = self._focus_bearing()
        wanted = focus if focus is not None else self._followed_bearing
        if wanted is None:
            return candidates[0]
        nearest = min(candidates, key=lambda d: abs(signed_angle_deg(pan_deg + d.bearing_cam_deg - wanted)))
        gate = float(self.c.get("follow_gate_deg", 15.0))
        if abs(signed_angle_deg(pan_deg + nearest.bearing_cam_deg - wanted)) > gate:
            self._riskier_since = None
            return None if focus is None and now - self._last_seen <= float(self.c.get("detection_hold_s", 0.4)) else candidates[0]
        if focus is not None or nearest.risk >= candidates[0].risk:
            self._riskier_since = None
            return nearest
        if self._riskier_since is None:
            self._riskier_since = now
        if now - self._riskier_since < float(self.c.get("follow_switch_s", 1.0)):
            return nearest
        self._riskier_since = None
        return candidates[0]

    def _on_roof(self, detection: PersonDetection, tilt_deg: float, distance_m: float | None = None) -> bool:
        """Feet (box bottom) more than camera.roof_min_deg above the horizon: on a roof, not in the
        water, whose surface is always below the horizon from a camera 0.4 m above it. Further off a
        low roof is barely above the horizon (0.2 m at 13 m: 1 deg): with a range, feet standing
        camera.roof_min_height_m or more above the water also count."""
        pitch = self.state.snapshot().imu.pitch_deg + tilt_deg
        feet_deg = box_bottom_elevation_deg(detection.box[2], self.c["vertical_fov_deg"], pitch)
        if feet_deg >= float(self.c.get("roof_min_deg", 5.0)):
            return True
        feet_m = float(self.c.get("camera_height_m", 0.4)) + (distance_m or 0.0) * tan(radians(feet_deg))
        return distance_m is not None and feet_m >= float(self.c.get("roof_min_height_m", 0.45))

    def _distance(self, detection: PersonDetection, bearing_body_deg: float, followed: bool = True, tilt_deg: float = 0.0) -> float | None:
        """Range along the water to the person; tilt_deg: the gimbal's tilt when the frame was taken."""
        snap = self.state.snapshot()
        # Somebody standing clear of the water (on a roof) or a swimmer: by the shape of the box and
        # where its bottom edge falls (perception.standing_score), the tilt counted as pitch.
        score = standing_score(detection.box, self._frame_aspect, self.c["vertical_fov_deg"], snap.imu.pitch_deg + tilt_deg)
        standing_min = float(self.c.get("standing_score_min", 2.5))
        elevated = score >= standing_min
        # Between water_score_max and standing_score_min the box could be either, and the two
        # readings of its range differ by standing_height_m / person_height_m (over three times).
        # Rolling on the waves, somebody in a doorway flickered across a single threshold and became
        # a second person next to the boat. Such a frame gives no range; a clearer one will.
        if float(self.c.get("water_score_max", standing_min)) < score < standing_min and source_needs_box(self.c):
            return None
        if followed and elevated != self._ranged_standing:
            self._ranged_standing = elevated
            self.log.info("person ranged as %s (score %.1f)", "standing" if elevated else "in the water", score)
        source = self.c["distance_source"]
        # fused: the LiDAR ranges only people standing on something, whose wall it hits. A swimmer is
        # below the scan plane: the return at their bearing is whatever stands behind them, and with
        # the camera looking sideways down a flooded street that is always a house.
        height_m = float(self.c.get("standing_height_m", self.c["person_height_m"])) if elevated else self.c["person_height_m"]
        # The box gives the range along the line of sight: up to a roof that is longer than along the water.
        elevation = snap.imu.pitch_deg + tilt_deg + detection.elevation_cam_deg
        box_range = estimate_distance_bbox(detection.box_height_frac, self.c["vertical_fov_deg"], height_m) * cos(radians(elevation))
        if source == "lidar" or (source == "fused" and elevated):
            obstacle = associate_person(bearing_body_deg, snap.obstacles, self.c["lidar_association_half_angle_deg"], self.c["min_target_distance_m"], self.c["max_target_distance_m"])
            # fused: the return must be the wall under the person, at about the range their box gives.
            # Bamboo standing 2 m in front of somebody on a roof 8 m away put them next to the boat.
            low, high = self.c.get("lidar_box_agreement", (0.6, 1.6))
            if obstacle and (source == "lidar" or detection.cropped or low * box_range <= obstacle.distance_m <= high * box_range):
                return obstacle.distance_m
            if source == "lidar":
                return None   # never navigate from a 2-D box alone
        if detection.cropped:
            # Too close to size up. The person the boat is going to: hold at the stand-off instead of
            # guessing. Anybody else, often somebody on a roof whose head is out of the frame: no
            # range. Placed at the stand-off they became a phantom right at the boat, "reached" at once.
            # main.py (the F407 boat) sets no focus: camera.cropped_is_standoff lets the one followed be held
            # at the stand-off all the same (the stand demo: somebody close to the camera was dropped as lost).
            held = snap.focus is not None or bool(self.c.get("cropped_is_standoff", False))
            if not (followed and held):
                return None
            # On the stand people stand in the LiDAR's plane: its return at their bearing, not the stand-off, which
            # put everybody close at 2.2 m (2026-11-28). On the water a swimmer is below the plane: never there.
            obstacle = self.c.get("cropped_is_standoff") and associate_person(
                bearing_body_deg, snap.obstacles, self.c["lidar_association_half_angle_deg"],
                self.c["min_target_distance_m"], self.c["max_target_distance_m"])
            return obstacle.distance_m if obstacle else self.standoff_m
        if not elevated:
            # A swimmer's waterline is below the horizon by atan(camera height / range). A box whose bottom
            # sits well above that is somebody standing clear of the water whose box came out wide
            # (people side by side on a roof merged into one): with the swimmer's figure their range would
            # read three times too short and the boat back off from a house 15 m away. No range then.
            bottom = box_bottom_elevation_deg(detection.box[2], self.c["vertical_fov_deg"], snap.imu.pitch_deg + tilt_deg)
            waterline = -degrees(atan(float(self.c.get("camera_height_m", 0.4)) / max(box_range, 0.1)))
            if bottom > waterline + float(self.c.get("waterline_tolerance_deg", 1.5)):
                return None
        # person_height_m is what a box covers of somebody in the water. Somebody standing clear of
        # it shows their whole height; with the swimmer's figure their range would read 2.5 times too short.
        # Somebody on a roof is held off at vehicle.roof_standoff_m (8 m): their range is needed beyond
        # max_target_distance_m, up to max_standing_distance_m.
        limit = float(self.c.get("max_standing_distance_m", self.c["max_target_distance_m"])) if elevated else self.c["max_target_distance_m"]
        return box_range if box_range <= limit else None

    def _recenter(self) -> None:
        step = float(self.c["recenter_step_deg"])
        self._pan = 0.0 if abs(self._pan) <= step else self._pan - step * (1 if self._pan > 0 else -1)
        off = self._tilt - self._tilt_home
        self._tilt = self._tilt_home if abs(off) <= step else self._tilt - step * (1 if off > 0 else -1)
        self._publish_pan(monotonic())

    def _scan_tilt(self) -> None:
        """The tilt of the sweep's row (RasterSweep); a pan-only sweep looks from the home tilt."""
        if self._tilt_on:
            self._tilt = float(getattr(self._scan, "tilt_deg", self._tilt_home))

    def view(self) -> dict:
        detection, pan_deg, distance_m, at = self._view_result
        return {"frame": self._view_frame, "box": detection.box if detection else None,
                "confidence": detection.confidence if detection else 0.0, "distance_m": distance_m,
                "in_water": detection.in_water if detection else None, "keypoints": detection.keypoints if detection else (),
                "risk": detection.risk if detection else None,
                "others": [(d.box, d.confidence, range_m, d.risk) for d, range_m in self._view_others],
                "boats": self._view_boats, "on_boat": self._view_ignored,
                "model": "YOLOv8n + MoveNet" if self._model is not None else "SSD MobileNet",
                "pan_deg": self._pan if detection is None else pan_deg, "tilt_deg": self._tilt if self._tilt_on else None,
                "scanning": self._scanning, "age_s": monotonic() - at}

    def _searching(self) -> bool:
        vehicle = self.state.snapshot().vehicle
        return self._scan is not None and (self._scan_always or (vehicle.armed and vehicle.mode in self._scan_modes
                                                                 and self._sweep_allowed()))

    def _save_snapshot(self, frame: np.ndarray, people: list[PersonDetection], followed: PersonDetection | None,
                       pan_deg: float, now: float) -> None:
        """Everybody in view with their box, skeleton and risk (in its colour); the person followed
        in a thicker box."""
        if not self._snapshot_dir or now - self._last_snapshot < float(self.c.get("snapshot_cooldown_s", 5.0)):
            return
        self._last_snapshot = now
        image = frame.copy()
        height, width = image.shape[:2]
        states = []
        for person in people:
            state = RISK_NAMES[person.risk] + (" ON BOAT" if person.on_boat else " NEAR CAMERA" if person.near_camera
                                               else " NO POSE" if person.in_water is None else "")
            colour = RISK_COLOURS[person.risk]
            states.append(state)
            ymin, xmin, ymax, xmax = person.box
            cv2.rectangle(image, (int(xmin * width), int(ymin * height)), (int(xmax * width), int(ymax * height)),
                          colour, 3 if person is followed else 1)
            cv2.putText(image, f"{state} {person.confidence:.2f}", (int(xmin * width) + 3, max(14, int(ymin * height) - 5)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, colour, 2)
            points = person.keypoints
            for a, b in EDGES:
                if len(points) > max(a, b) and points[a][2] > 0.25 and points[b][2] > 0.25:
                    cv2.line(image, (int(points[a][0] * width), int(points[a][1] * height)),
                             (int(points[b][0] * width), int(points[b][1] * height)), (255, 200, 0), 2)
            for x, y, score in points:
                if score > 0.25:
                    cv2.circle(image, (int(x * width), int(y * height)), 3, (0, 255, 255), -1)
        cv2.putText(image, f"{len(states)} in view  pan {pan_deg:+.0f} deg", (8, height - 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        directory = Path(self._snapshot_dir)
        directory.mkdir(parents=True, exist_ok=True)
        path = directory / f"person_{strftime('%Y%m%d_%H%M%S')}.jpg"
        cv2.imwrite(str(path), image)
        self.log.warning("person in view: %s, pan %+.0f deg, saved %s", ", ".join(states), pan_deg, path)

    def _publish_pan(self, now: float) -> None:
        with self._pan_lock:
            if abs(self._pan - self._sent_pan) >= 0.5 or abs(self._tilt - self._sent_tilt) >= 0.5 or now - self._sent_at >= 0.25:
                if self._tilt_on:
                    self.send_pan(self._pan, self._tilt)
                else:
                    self.send_pan(self._pan)
                self._sent_pan, self._sent_tilt, self._sent_at = self._pan, self._tilt, now
                self._looked.append((now, self._pan, self._tilt))

    def _looking(self, at: float) -> tuple[float, float]:
        """(pan, tilt) commanded at that time; the present ones while nothing that old is known."""
        with self._pan_lock:
            for time, pan, tilt in reversed(self._looked):
                if time <= at:
                    return pan, tilt
            return self._pan, self._tilt

    def _track(self, person: PersonDetection, pan_deg: float, tilt_deg: float, now: float) -> None:
        """Turn toward the person seen while the camera looked at (pan_deg, tilt_deg): toward the angle
        they stand at, at the same speed whatever the detector's frame rate."""
        with self._pan_lock:
            gain = 1.0 - exp(-min(0.5, max(0.0, now - self._tracked_at)) / float(self.c.get("track_tau_s", 0.5)))
            self._tracked_at = now
            self._pan = track_pan(self._pan, pan_deg + person.bearing_cam_deg - self._pan, gain, self.c["pan_deadband_deg"], self.c["pan_limit_deg"])
            if self._tilt_on:
                self._tilt = track_pan(self._tilt, tilt_deg + person.elevation_cam_deg - self._tilt, gain,
                                       float(self.c.get("tilt_deadband_deg", self.c["pan_deadband_deg"])), self._tilt_high, self._tilt_low)
            self._publish_pan(now)

    def _sweep_step(self, now: float) -> None:
        """Move a smooth sweep on to `now` and send the angle; nothing outside a smooth sweep."""
        with self._pan_lock:
            if self._scanning and isinstance(self._scan, SweepPattern):
                self._pan = self._scan.frame_done(now)
                self._scan_tilt()
                self._publish_pan(now)

    def _nobody_to_follow(self, now: float) -> None:
        """No one to follow in this frame. After detection_hold_s the target is dropped and the
        camera looks toward the rescue logic's person, or sweeps, or comes back ahead."""
        if now - self._last_seen <= self.c["detection_hold_s"]:
            return
        self.state.update_human_target(None)
        self._followed_bearing = None
        self._roof_votes.clear()
        focus = self._focus_bearing()
        if focus is not None:
            # The rescue logic is going to somebody not in the frame: look their way.
            self._scanning = False
            self._pan = max(-float(self.c["pan_limit_deg"]), min(float(self.c["pan_limit_deg"]), focus))
            self._publish_pan(now)
        elif now - self._last_seen > self.c["recenter_after_s"]:
            if self._searching():
                with self._pan_lock:
                    self._pan = self._scan.frame_done(now) if self._scanning else self._scan.start(now, self._pan)
                    self._scan_tilt()
                    self._scanning = True
                    self._publish_pan(now)
            else:
                self._scanning = False
                self._recenter()

    def _pan_loop(self) -> None:
        period = 1.0 / self._pan_rate_hz
        while not self.stop.is_set():
            self._sweep_step(monotonic())
            self.stop.wait(period)

    @property
    def fps(self) -> float | None:
        """The detector's frames a second over the last FPS_WINDOW_S; None while it is off (no route)
        or has not run for that long. Sent to the dashboard in $HBT (main.py)."""
        if not self._detector_on:
            return None
        now = monotonic()
        recent = [t for t in tuple(self._frame_times) if now - t <= FPS_WINDOW_S]
        return len(recent) / FPS_WINDOW_S if recent else None

    def _log_rate(self, now: float, busy_s: float) -> None:
        """Every RATE_LOG_S of detection: frames a second and the detector's time per frame, to measure
        the model, camera.num_threads and whatever else runs on the Pi."""
        self._frame_times.append(now)
        if self._rate_start is None:
            self._rate_start, self._rate_frames, self._rate_busy = now, 0, 0.0
        self._rate_frames += 1
        self._rate_busy += busy_s
        if now - self._rate_start >= RATE_LOG_S:
            self.log.info("detector: %.1f frames/s, %.0f ms a frame (%d frames in %.0f s, %s threads)",
                          self._rate_frames / (now - self._rate_start), 1000.0 * self._rate_busy / self._rate_frames,
                          self._rate_frames, now - self._rate_start, self.c.get("num_threads") or "default")
            self._rate_start, self._rate_frames, self._rate_busy = now, 0, 0.0

    def run(self) -> None:
        # tflite-runtime on the Pi; it has no wheels for Python 3.12, where its
        # successor ai-edge-litert takes over (the simulator under WSL).
        try:
            from tflite_runtime.interpreter import Interpreter
        except ImportError:
            try:
                from ai_edge_litert.interpreter import Interpreter
            except ImportError:
                self.log.error("neither tflite-runtime nor ai-edge-litert is installed; camera worker disabled")
                return
        interpreter, details = None, []
        if self.c.get("model", "ssd") == "yolo_movenet":
            from modules.edge_model import EdgeModel
            self._model = EdgeModel(Interpreter, self.c)
            self.log.info("detector: YOLOv8n %d px + %s", self._model.size, "MoveNet" if self.c.get("pose_model_path") else "no pose")
        else:
            from modules.edge_model import make_interpreter
            interpreter = make_interpreter(Interpreter, self.c["model_path"], self.c.get("num_threads"))
            interpreter.allocate_tensors()
            details = interpreter.get_input_details() + interpreter.get_output_details()
        gazebo = self.c.get("source", "device") == "gazebo"

        def open_capture():
            if gazebo:
                from modules.gazebo_io import GazeboCapture   # simulator only: needs the Gazebo bindings
                cap = GazeboCapture(self.c["gazebo_topic"])
            else:
                device = self.c["device"]
                # An index (0) or a path (/dev/v4l/by-id/...): the index follows the plugging order.
                cap = cv2.VideoCapture(device, cv2.CAP_V4L2) if isinstance(device, str) else cv2.VideoCapture(int(device))
            if not cap.isOpened():
                cap.release()
                return None
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)   # a queue of old frames delays the camera servo loop
            return cap

        # A USB camera can drop off the bus and come back: camera_lost_s without a frame and it is reopened.
        camera = CameraReader(open_capture, str(self.c["gazebo_topic"] if gazebo else self.c["device"]),
                              float(self.c.get("camera_lost_s", 2.0)), self.log)
        max_fps = float(self.c.get("max_fps", 0.0))
        self.log.info("vision worker started, search sweep %s", "off" if self._scan is None
                      else f"smooth +-{self._scan.limit:.0f} deg at {self._scan.rate:.0f} deg/s" if isinstance(self._scan, SweepPattern)
                      else f"steps {self._scan.angles} deg")
        if isinstance(self._scan, SweepPattern) and self._pan_rate_hz > 0:
            threading.Thread(target=self._pan_loop, name="camera-pan", daemon=True).start()
        try:
            while not self.stop.is_set():
                frame = camera.read()
                if frame is None:
                    continue
                now = monotonic()
                self._view_frame = frame
                self._frame_aspect = frame.shape[1] / frame.shape[0]
                if not self._detect_allowed():
                    if self._detector_on:
                        # No route: nobody to look for. Forget whoever was in view.
                        self.log.info("detector off: no route from the dashboard")
                        self._detector_on = False
                        self.state.update_human_targets((), None)
                        self._followed_bearing = None
                        self._view_others = []
                    with self._pan_lock:
                        self._scanning = False
                        if self._pan != 0.0 or self._tilt != self._tilt_home:
                            self._recenter()   # a step a frame until the camera looks ahead
                    self._view_result = (None, self._pan, None, now)
                    self.stop.wait(IDLE_FRAME_S)   # the viewer still gets a picture, the CPU rests
                    continue
                if not self._detector_on:
                    self.log.info("detector on: a route to run")
                    self._detector_on = True
                self._sweep_step(now)        # without the pan thread (pan_rate_hz: 0), once per frame
                pan_at_capture, tilt_at_capture = self._looking(now - float(self.c.get("pan_lag_s", 0.2)))
                # Simulator only (camera.max_fps): hold the detector to the rate expected of the Pi.
                if max_fps and now - self._last_frame < 1.0 / max_fps:
                    continue
                if self._scanning and not self._scan.usable(now):
                    continue   # the servo is still moving: blurred frame, angle unknown
                self._last_frame = now
                detections = self._detect(interpreter, details, frame)
                busy = monotonic() - now
                now = monotonic()
                self._log_rate(now, busy)
                detection = self._follow(detections, pan_at_capture, now) if detections else None
                if detection is not None:
                    with self._pan_lock:
                        self._scanning = False   # somebody to follow in view: stop the sweep, the servo now follows them
                    self._last_seen = now
                if detections:
                    self._save_snapshot(frame, detections, detection, pan_at_capture, now)
                # Everybody in the frame goes to the rescue logic, each with a bearing, a range and a risk.
                targets, target, others = [], None, []
                previous_bearing = self._followed_bearing
                for found in detections:
                    bearing_body = signed_angle_deg(pan_at_capture + found.bearing_cam_deg)
                    distance = self._distance(found, bearing_body, followed=found is detection, tilt_deg=tilt_at_capture)
                    on_roof = self._on_roof(found, tilt_at_capture, distance)
                    if found is detection:
                        # On a low roof the feet are a degree or so above the horizon and the waves blur
                        # that, while one odd box puts a swimmer on a roof: the person followed is on a
                        # roof when 4 of their last 10 frames say so. A jump to somebody else (more than
                        # follow_gate_deg) starts the count again.
                        if previous_bearing is None or abs(signed_angle_deg(bearing_body - previous_bearing)) > float(self.c.get("follow_gate_deg", 15.0)):
                            self._roof_votes.clear()
                        self._roof_votes.append(on_roof)
                        on_roof = sum(self._roof_votes) >= 4
                        if on_roof != self._roof_held:
                            self._roof_held = on_roof
                            self.log.info("person followed %s", "on a roof: held off at vehicle.roof_standoff_m" if on_roof else "not on a roof")
                        self._followed_bearing = bearing_body
                        self._view_result = (detection, pan_at_capture, distance, now)
                    elif not found.on_boat:         # those are drawn from on_boat
                        others.append((found, distance))
                    if distance is not None:
                        targets.append(HumanTarget(bearing_body, distance, found.confidence, now, found.risk, on_roof))
                        if found is detection:
                            target = targets[-1]
                self._view_others = others
                if detection is None:
                    # Nobody in view, or only people on a boat: the camera searches on.
                    self._view_result = (None, self._pan, None, now)
                    self._nobody_to_follow(now)
                    if targets:
                        # The person followed until detection_hold_s ago stays the target meanwhile.
                        self.state.update_human_targets(tuple(targets), self.state.snapshot().human_target)
                    continue
                self._track(detection, pan_at_capture, tilt_at_capture, now)
                self.state.update_human_targets(tuple(targets), target)
                if target is None:
                    continue
                if now - self._last_report >= self.c["report_cooldown_s"]:
                    self.on_confirmed(target)
                    self._last_report = now
        finally:
            camera.release()
