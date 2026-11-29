"""The buoy's own way to the Worker over WiFi while its LoRa is out (2026-11-28).

The shore station is only a bridge: it posts what it hears to POST /api/ingest and asks GET /api/downlink every
5 s for what to send (esp32-lora-station/main/main.c). With the radio silent the buoy's Pi does both for itself,
with the station's token: its frames go up marked "via": "wifi" (the Worker gives them the last radio reading, so
every page shows the buoy as ever), and what the station would have sent it over LoRa is read from the downlink:
its route, the STOP and the call home, its parking spot, and the people another boat looks after ($SKP).
Shared by PHAO-01 (modules/wifi_fallback.py) and PHAO-02 (Phao_2/pi4/main.py).
"""
from __future__ import annotations

import json
import urllib.request
from pathlib import Path

TIMEOUT_S = 4.0
CLAIMED, RESCUED = 1, 2       # the Worker's claim codes (cloud/src/hub.js CLAIM_CODE)


def load_token(path: str | None) -> str | None:
    """The station's ingest token, kept in a file of its own on the Pi (never in git)."""
    if not path:
        return None
    try:
        token = Path(path).expanduser().read_text(encoding="utf-8").strip()
    except OSError:
        return None
    return token or None


class Cloud:
    def __init__(self, url: str, token: str) -> None:
        self.url, self.token = url.rstrip("/"), token

    def _request(self, path: str, body: dict | None = None) -> dict:
        data = None if body is None else json.dumps(body).encode()
        # A browser-like name: the plain urllib one is refused by some front ends (modules/demo_switch.py)
        headers = {"Authorization": "Bearer " + self.token, "User-Agent": "Mozilla/5.0"}
        if data is not None:
            headers["Content-Type"] = "application/json"
        request = urllib.request.Request(self.url + path, data=data, headers=headers,
                                         method="GET" if data is None else "POST")
        with urllib.request.urlopen(request, timeout=TIMEOUT_S) as reply:
            return json.load(reply)

    def post(self, body: dict) -> dict:
        """One frame as the station posts it. Raises on no internet or a refusal."""
        return self._request("/api/ingest", {**body, "via": "wifi"})

    def downlink(self) -> dict:
        return self._request("/api/downlink")


def route_for(data: dict, me: str) -> tuple[int, bool, tuple[tuple[float, float], ...]] | None:
    """(rev, loop, points) of the route still to be given to this buoy, None when none is waiting."""
    for route in data.get("routes") or ():
        if route.get("id") == me and isinstance(route.get("rev"), int) and route["rev"] > 0:
            points = tuple((float(lat), float(lon)) for lat, lon in route.get("pts") or ())
            return route["rev"], bool(route.get("loop")), points
    return None


def commands(data: dict, me: str) -> tuple[bool, bool, tuple[float, float] | None]:
    """(hold, ret, home) of this buoy: the dashboard's STOP, its call home, and its own parking spot."""
    home = (data.get("home") or {}).get(me)
    return (bool((data.get("hold") or {}).get(me)), bool((data.get("ret") or {}).get(me)),
            (float(home[0]), float(home[1])) if home else None)


def skips(data: dict, me: str) -> list[tuple[float, float]]:
    """The people this buoy leaves alone, as the station's $SKP: those another boat looks after, and anybody rescued
    (its own too). Rows of claims: [lat, lon, owner, code]."""
    out = []
    for row in data.get("claims") or ():
        try:
            lat, lon, owner, code = float(row[0]), float(row[1]), str(row[2]), int(row[3])
        except (TypeError, ValueError, IndexError):
            continue
        if code == RESCUED or (code == CLAIMED and owner and owner != me):
            out.append((lat, lon))
    return out
