"""Obstacles around the boat as 72 sectors of 5 deg, for the viewer's map.

Two sources: LiDAR returns, and keep-out circles around people already attended. The person the
boat is going to, or holding next to, is taken out of the LiDAR data.
"""
from __future__ import annotations

import math

from modules.state_store import Snapshot, StateStore
from utils.geometry import bearing_deg, haversine_m, signed_angle_deg

SECTORS = 72
SECTOR_DEG = 360.0 / SECTORS


def sectors(objects: list[tuple[float, float, float]], min_m: float, max_m: float) -> list[int]:
    """objects: (bearing from the bow in degrees, clockwise; distance to the centre in m; radius in m).
    Returns centimetres per sector, sector 0 centred on the bow, clockwise; max + 1 cm means clear."""
    clear = int(max_m * 100) + 1
    out = [clear] * SECTORS
    for bearing, distance, radius in objects:
        edge = distance - radius
        if edge > max_m:
            continue
        edge = max(edge, min_m)
        # Half-angle the circle subtends; an object the boat is inside of covers everything.
        half = 180.0 if distance <= radius else math.degrees(math.asin(radius / distance))
        first = math.floor((bearing - half) / SECTOR_DEG + 0.5)
        last = math.floor((bearing + half) / SECTOR_DEG + 0.5)
        for index in range(first, min(last, first + SECTORS - 1) + 1):
            out[index % SECTORS] = min(out[index % SECTORS], int(edge * 100))
    return out


def _polar(snap: Snapshot, lat: float, lon: float) -> tuple[float, float]:
    """Bearing from the bow (degrees, clockwise) and distance of a map position."""
    bearing = signed_angle_deg(bearing_deg(snap.gps.lat_deg, snap.gps.lon_deg, lat, lon) - snap.imu.yaw_deg)
    return bearing, haversine_m(snap.gps.lat_deg, snap.gps.lon_deg, lat, lon)


def objects_from(snap: Snapshot, keep_outs: list[tuple[float, float]], keep_out_radius_m: float,
                 attending: tuple[float, float] | None = None) -> list[tuple[float, float, float]]:
    found = [(o.bearing_body_deg, o.distance_m, o.width_m / 2.0) for o in snap.obstacles]
    if snap.gps.fix < 3:
        return found
    if attending is not None:
        bearing, distance = _polar(snap, *attending)

        def apart(o: tuple[float, float, float]) -> float:
            return math.sqrt(max(0.0, o[1] ** 2 + distance ** 2 - 2.0 * o[1] * distance * math.cos(math.radians(o[0] - bearing))))
        found = [o for o in found if apart(o) > keep_out_radius_m]
    for lat, lon in keep_outs:
        found.append((*_polar(snap, lat, lon), keep_out_radius_m))
    return found


def lidar_fresh(scan_timestamp: float, now: float, stale_s: float | None) -> bool:
    """Whether the obstacle list may be sent: always without a LiDAR (stale_s None), else only
    while its last revolution is recent."""
    return stale_s is None or now - scan_timestamp <= stale_s
