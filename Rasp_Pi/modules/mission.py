"""What the STM32 boat is doing (main.py): the mission state machine above the navigator.

IDLE       no route to run (none sent yet, an empty one sent, or the last waypoint reached):
           stand still. With follow.only_on_route false (the bench) people are followed anyway.
PATROL     the route's waypoints, the camera sweeping for people, BAPF avoiding obstacles.
FOLLOW     the person with the highest risk in view, nearest first (modules/follow.py: confirmed
           in a few frames, gone to along the camera's bearing, held at the stand-off). Back to
           PATROL when the person presses the confirm button on the buoy (they took the supplies:
           that person is ignored for follow.ignore_s), after follow.lost_s without a sighting, or
           after follow.max_hold_s with the same person and no press (they may not be able to:
           that person is ignored for follow.hold_ignore_s and the route goes on).
RETURN     from PATROL or FOLLOW when the F407 says the shore station has not been heard for a
           while ($LNK shore_ok 0), or from any state when the admin calls the boat home from the
           dashboard ($LNK ret 1, docs/fleet-control.md): straight home, following nobody, still
           reporting people. Called home, the boat stays home until the admin releases it.
           Home is this boat's parking spot by the station, or the station's GPS position ($LNK), brought return.fence_margin_m inside
           the geofence when the station stands outside it; with no home ever heard, where the
           boat was when the current route was accepted.
HOME_HOLD  within return.arrive_radius_m of home: stand still.
FORMATION  the shore station put the boat in a formation ($FOL, docs/fleet-control.md): instead of a route
           it keeps its place beside the leader, whose beacons the F407 hears ($LDR; modules/formation.py),
           the camera sweeping and people followed as on PATROL, then back to its place. The leader
           not heard for formation.leader_stale_s: stand still.
CLAIMS     not a state: the shore station gives each person to the first boat that reported them ($SKP,
           docs/victim-claim.md). Within follow.claim_radius_m of a person another boat looks after (or
           rescued), for follow.claim_ttl_s after the station last named them, nobody is followed or
           reported; a boat following such a person leaves them and goes on.
           When the shore link comes back, RETURN and HOME_HOLD go back to PATROL at the waypoint
           the boat was going to (the Route is kept), or to IDLE without one.

Nobody is followed while on a boat (risk SAFE). Reports to the shore ($TXD VICTIM_FOUND, Report):
everybody the camera confirms, once each (Reporter: SAFE people too, the same person not twice
within report_dedup_m); while following, a change of the person's risk, and every
follow.report_every_s their reckoned position if it moved more than report_moved_m.

The safety arbiter (modules/safety.py) stays on top of whatever this asks for.
"""
from __future__ import annotations

import logging
from collections import deque
from dataclasses import dataclass, field, replace

from modules.demo_switch import DemoSwitch
from modules.follow import FOLLOW as FOLLOWING, Follow, boat_position
from modules.formation import FormationGoal, FormationKeeper
from modules.state_store import RISK_NAMES, SAFE, HumanTarget, Snapshot
from modules.waypoints import Route
from utils.geometry import bearing_deg, clamp, haversine_m, offset_latlon, signed_angle_deg

IDLE, PATROL, FOLLOW, RETURN, HOME_HOLD, FORMATION = "IDLE", "PATROL", "FOLLOW", "RETURN", "HOME_HOLD", "FORMATION"
# In a turn the aim point grows from mission.lookahead_m to AIM_PER_TURN_RADIUS turn radii (vehicle.turn_radius_m): a
# point nearer than the radius cannot be reached, and pure pursuit orbits it (the loops at the lane ends, round 4).
# Only in a turn: a fixed 9 m made the boats rejoin their lanes slowly (formation, open water, 2.2 -> 4.3 m off, round
# 5). It grows as the bow is AIM_TURN_FROM_DEG to AIM_TURN_TO_DEG off the leg, at once; it shrinks over AIM_SHRINK_S.
AIM_PER_TURN_RADIUS = 1.5
AIM_TURN_FROM_DEG, AIM_TURN_TO_DEG = 30.0, 90.0
AIM_SHRINK_S = 5.0
HOLD_FORGET_S = 30.0   # the same person found again within this long goes on with the time already spent there


@dataclass(frozen=True)
class Report:
    """One $TXD,seq,VICTIM_FOUND,lat,lon,conf,risk to the shore."""
    lat: float               # 0, 0 without a GPS fix
    lon: float
    confidence: float
    risk: int
    why: str                 # "found" | "risk" (the followed person's changed) | "moved" (the periodic one)
                             # | "again" (still there, placed from the assumed position: Reporter)


@dataclass(frozen=True)
class Step:
    planned: Snapshot        # for the navigator: its waypoint and human_target set by the state
    reports: list[Report]
    supplies_taken: bool     # the confirm button was pressed since the last step


@dataclass
class _Track:
    """Somebody the Reporter is seeing, by compass bearing and range."""
    world_deg: float
    distance_m: float
    times: deque = field(default_factory=deque)
    confidence: float = 0.0
    risk: int = 1
    reported: bool = False
    reported_at: float = 0.0



def _reckon(snap: Snapshot, world_deg: float, distance_m: float) -> tuple[float, float] | None:
    boat = boat_position(snap)
    return None if boat is None else offset_latlon(*boat, world_deg, distance_m)


def _same(snap: Snapshot, position: tuple[float, float] | None, world_deg: float,
          other_position: tuple[float, float] | None, other_world_deg: float, radius_m: float, gate_deg: float) -> bool:
    """Same person: within radius_m by reckoned position when both have one, else by compass bearing."""
    if position is not None and other_position is not None:
        return haversine_m(*position, *other_position) <= radius_m
    return abs(signed_angle_deg(world_deg - other_world_deg)) <= gate_deg


class Reporter:
    """Everybody the camera sees, followed or not, is reported once: seen in confirm_frames
    detector passes within confirm_s (as Follow confirms), and not within dedup_m of somebody
    already reported. Without a GPS fix people are told apart by compass bearing only, and such a
    report is forgotten after forget_s (the boat may have moved since).
    Placed from the assumed position (the judges' demo, demo.assumed_position) somebody seen there is told
    "again" every forget_s, still in view or back in it (a VICTIM_UPDATE, not counted by the F407): the boat
    never moves there, so after the dashboard's "Xoá hết" they came back only with a restart of this program
    (2026-11-27)."""

    def __init__(self, confirm_frames: int, confirm_s: float, dedup_m: float = 5.0, gate_deg: float = 10.0,
                 forget_s: float = 60.0) -> None:
        self.confirm_frames, self.confirm_s = confirm_frames, confirm_s
        self.dedup_m, self.gate_deg, self.forget_s = dedup_m, gate_deg, forget_s
        self._tracks: list[_Track] = []
        # position, compass bearing, when, placed from the assumed position
        self._reported: list[tuple[tuple[float, float] | None, float, float, bool]] = []
        self._frame = float("-inf")   # timestamp of the last detector pass taken

    def observe(self, snap: Snapshot, now: float, claimed: tuple[tuple[float, float], ...] = (),
                claim_m: float = 6.0) -> list[Report]:
        """claimed: people another boat looks after (docs/victim-claim.md), not reported again."""
        fresh = [t for t in snap.human_targets if t.timestamp > self._frame]
        if fresh:
            self._frame = max(t.timestamp for t in fresh)
        for target in fresh:
            world = (snap.imu.yaw_deg + target.bearing_body_deg) % 360.0
            track = next((k for k in self._tracks if abs(signed_angle_deg(world - k.world_deg)) <= self.gate_deg
                          and abs(target.distance_m - k.distance_m) <= max(2.0, 0.35 * target.distance_m)), None)
            if track is None:
                track = _Track(world, target.distance_m)
                self._tracks.append(track)
            track.world_deg, track.distance_m = world, target.distance_m
            track.confidence, track.risk = target.confidence, target.risk
            track.times.append(now)
        for track in self._tracks:
            while track.times and now - track.times[0] > self.confirm_s:
                track.times.popleft()
        self._tracks = [k for k in self._tracks if k.times]
        assumed = snap.assumed_position is not None and (snap.gps.fix < 2 or snap.assumed_forced)
        self._reported = [r for r in self._reported if r[0] is not None or now - r[2] <= self.forget_s]
        reports = []
        for track in self._tracks:
            if len(track.times) < self.confirm_frames:
                continue
            if track.reported and not (assumed and now - track.reported_at >= self.forget_s):
                continue
            again = track.reported
            track.reported, track.reported_at = True, now
            position = _reckon(snap, track.world_deg, track.distance_m)
            match = next((i for i, (p, w, _, _) in enumerate(self._reported)
                          if _same(snap, position, track.world_deg, p, w, self.dedup_m, self.gate_deg)), None)
            if match is not None:
                when, by_assumed = self._reported[match][2:]
                if not (by_assumed and now - when >= self.forget_s):
                    continue      # told already: with a real fix for good, from the assumed position for forget_s
                del self._reported[match]
                again = True      # back in view after a while: the shore may have dropped them ("Xoá hết")
            if position is not None and any(haversine_m(*position, *c) <= claim_m for c in claimed):
                continue
            self._reported.append((position, track.world_deg, now, assumed))
            lat, lon = position if position is not None else (0.0, 0.0)
            reports.append(Report(lat, lon, track.confidence, track.risk, "again" if again else "found"))
        return reports


class Mission:
    def __init__(self, config: dict, route: Route, only_on_route: bool) -> None:
        follow, back = config.get("follow", {}), config.get("return", {}) or {}
        self.follow = Follow(follow)
        self.reporter = Reporter(self.follow.confirm_frames, self.follow.confirm_s, float(follow.get("report_dedup_m", 5.0)))
        self.route = route
        self.only_on_route = only_on_route
        # Indoors there is no GPS: people are placed from this position (config/judge_demo.yaml), nothing is steered by it.
        demo = config.get("demo", {}) or {}
        assumed = demo.get("assumed_position")
        self.assumed = tuple(float(v) for v in assumed) if assumed else None
        # The switch (dashboard button, or a file): while it is on the assumed position beats a real fix
        self.demo_switch = DemoSwitch(demo.get("flag_file"), demo.get("url")) if assumed else None
        self._flag_on, self._flag_due = False, float("-inf")
        # Steer at a point this far along the leg, not at the waypoint (modules/waypoints.py Route.aim); 0: at the waypoint
        self.lookahead_m = float((config.get("mission", {}) or {}).get("lookahead_m", 5.0))
        # ... and in a turn up to AIM_PER_TURN_RADIUS turn radii (aim_m)
        radius = float((config.get("vehicle", {}) or {}).get("turn_radius_m", 0.0))
        self.turn_lookahead_m = max(self.lookahead_m, AIM_PER_TURN_RADIUS * radius) if self.lookahead_m > 0.0 else 0.0
        self._aim_m, self._aim_at = self.lookahead_m, None
        self.report_every_s = float(follow.get("report_every_s", 20.0))
        self.report_moved_m = float(follow.get("report_moved_m", 3.0))
        self.risk_frames = int(follow.get("risk_frames", 2))
        self.ignore_s = float(follow.get("ignore_s", 60.0))
        self.ignore_m = float(follow.get("ignore_radius_m", 5.0))
        self.max_hold_s = float(follow.get("max_hold_s", 0.0))         # 0: as long as they are in view
        self.hold_ignore_s = float(follow.get("hold_ignore_s", 600.0))
        self.claim_ttl_s = float(follow.get("claim_ttl_s", 120.0))
        self.claim_m = float(follow.get("claim_radius_m", 6.0))
        self.arrive_m = float(back.get("arrive_radius_m", 3.0))
        self.margin_m = float(back.get("fence_margin_m", 2.0))
        # A pack below battery_low_pct takes the boat home, whatever it was doing, until it reads
        # battery_ok_pct again (a fresh pack): it must not run flat out on the water.
        self.battery_low_pct = float(back.get("battery_low_pct", 20))
        self.battery_ok_pct = float(back.get("battery_ok_pct", 30))
        # Either way only a reading held for battery_hold_s: the pack sags under the motors (10.94 V,
        # read 15 %, on the stand 2026-10-22) and is back up 1.5 s later.
        self.battery_hold_s = float(back.get("battery_hold_s", 0.0))
        self.low_battery = False
        self._battery_since: float | None = None   # the reading has been on the other side since
        self.log = logging.getLogger(__name__)
        self.state = IDLE
        self.home: tuple[float, float] | None = None          # the shore station, from $LNK
        self.route_start: tuple[float, float] | None = None   # the boat when the route was accepted
        self._start_pending = True
        self._presses = -1
        self._ignored: list[tuple[float, tuple[float, float] | None, float]] = []   # until, position, compass bearing
        # People another boat looks after ($SKP): position -> until; _skip_seen: the newest $SKP taken
        self._claimed: dict[tuple[float, float], float] = {}
        self._why_at = 0.0                 # the last 'people seen, none followed' log line (_pick)
        self._skip_seen = float("-inf")
        self._risk = 0                     # the followed person's risk last reported
        self._risk_new, self._risk_count, self._risk_seen = 0, 0, 0.0
        self._report_at = 0.0
        self._report_pos: tuple[float, float] | None = None
        # The person followed: since when, where (position, compass bearing), last seen followed.
        self._hold: tuple[float, tuple[float, float] | None, float] | None = None
        self._hold_last = float("-inf")
        self._called_home = False   # the last $LNK carried RETURN from the shore station
        # In formation the boat may go a little faster than on its own, to catch up with its place.
        vehicle = config.get("vehicle", {}) or {}
        keep = config.get("formation", {}) or {}
        self.keeper = FormationKeeper(keep, float(keep.get("max_speed_mps", 1.4 * float(vehicle.get("max_speed_mps", 0.5)))))
        # Leading a formation: this share of the top speed (the followers cannot go faster than the top speed either)
        self.leader_speed_mps = float(keep.get("leader_speed_ratio", 0.7)) * float(vehicle.get("max_speed_mps", 0.5))
        self.in_formation = False
        self.formation_goal: FormationGoal | None = None

    # -- route and home ---------------------------------------------------------------------
    def set_route(self, route: Route) -> None:
        """A new route from the dashboard. Where the boat is at the next GPS fix becomes the way
        home when no shore station position was ever heard."""
        self.route = route
        self._start_pending = True

    def aim_m(self, snap: Snapshot, now: float) -> float:
        """How far along the leg the boat steers (AIM_* above)."""
        r = self.route
        want = self.lookahead_m
        if self.turn_lookahead_m > self.lookahead_m and r.current is not None and (r.index > 0 or r.laps):
            last = r.waypoints[r.index - 1]
            off = abs(signed_angle_deg(bearing_deg(*last, *r.current) - snap.imu.yaw_deg))
            share = clamp((off - AIM_TURN_FROM_DEG) / (AIM_TURN_TO_DEG - AIM_TURN_FROM_DEG), 0.0, 1.0)
            want += share * (self.turn_lookahead_m - self.lookahead_m)
        dt = 0.0 if self._aim_at is None else max(now - self._aim_at, 0.0)
        self._aim_m = want if want >= self._aim_m else self._aim_m + (want - self._aim_m) * min(1.0, dt / AIM_SHRINK_S)
        self._aim_at = now
        return self._aim_m

    def home_goal(self) -> tuple[float, float] | None:
        home = self.home or self.route_start
        return None if home is None else self.route.clamp_inside_fence(*home, self.margin_m)

    @property
    def sweeping(self) -> bool:
        """Whether the camera should sweep for people: not while standing still for want of a route."""
        return not (self.state == IDLE and self.only_on_route)

    @property
    def detecting(self) -> bool:
        """Whether the person detector should run: not while standing still for want of a route
        (nobody is followed or reported then, and the Pi stays cool). On again with the route."""
        return self.sweeping

    def _base(self) -> str:
        if self.in_formation:
            return FORMATION
        return PATROL if self.route.current is not None else IDLE

    def _enter(self, state: str, why: str) -> None:
        if state != self.state:
            self.log.warning("%s -> %s: %s", self.state, state, why)
            self.state = state

    # -- the step -----------------------------------------------------------------------------
    def step(self, snap: Snapshot, now: float) -> Step:
        if self.demo_switch is not None and now >= self._flag_due:
            self._flag_due = now + 1.0
            on = self.demo_switch.on
            if on != self._flag_on:
                self._flag_on = on
                self.log.warning("demo GPS switch %s", "ON: people placed from the assumed position" if on else "off")
        snap = replace(snap, assumed_position=self.assumed, assumed_forced=self._flag_on)
        fix = snap.gps.fix >= 2
        role = snap.link.follow
        # The station gives the leader itself a place 0 m right and 0 m back (no follower ever has it): it sails its
        # route as on its own, only slower, so that its followers have speed to spare to catch up with their places.
        leading = role is not None and role[1] == 0.0 and role[2] == 0.0
        if leading:
            role = None
        self.in_formation = role is not None
        for lat, lon, heard in snap.skips:
            if heard > self._skip_seen:
                self._claimed[(lat, lon)] = now + self.claim_ttl_s
        self._skip_seen = max((s[2] for s in snap.skips), default=self._skip_seen)
        self._claimed = {p: until for p, until in self._claimed.items() if until > now}
        reports = self.reporter.observe(snap, now, tuple(self._claimed), self.claim_m)
        if snap.link.home is not None:
            self.home = snap.link.home
        if self._start_pending and fix and self.route.waypoints:
            self.route_start, self._start_pending = (snap.gps.lat_deg, snap.gps.lon_deg), False
        supplies = self._pressed(snap.system.confirm_presses)
        self._ignored = [i for i in self._ignored if i[0] > now]

        battery = snap.system.battery_pct
        charged = False
        crossing = battery >= 0 and (battery >= self.battery_ok_pct if self.low_battery else battery < self.battery_low_pct)
        self._battery_since = (now if self._battery_since is None else self._battery_since) if crossing else None
        if crossing and now - self._battery_since >= self.battery_hold_s:
            self._battery_since = None
            self.low_battery = not self.low_battery
            charged = not self.low_battery
            if self.low_battery:
                self.log.warning("battery %d%%, below %.0f%% for %.0f s: going home", battery, self.battery_low_pct, self.battery_hold_s)
            else:
                self.log.warning("battery %d%% again: free to run", battery)

        if self.state not in (RETURN, HOME_HOLD) and self.low_battery:
            self.follow.stand_by(snap)
            self._enter(RETURN, f"battery {battery}%: going home")
        elif self.state not in (RETURN, HOME_HOLD) and snap.link.ret:
            self.follow.stand_by(snap)
            self._enter(RETURN, "called home from the shore station")
        elif self.state in (PATROL, FOLLOW, FORMATION) and not snap.link.shore_ok:
            self.follow.stand_by(snap)
            heard = f"{snap.link.heard_ago_s:.0f} s ago" if snap.link.heard_ago_s >= 0 else "never"
            self._enter(RETURN, f"shore station not heard ({heard}): going home")
        elif self.state in (RETURN, HOME_HOLD) and snap.link.shore_ok and not self.low_battery and not snap.link.ret:
            why = "battery back" if charged else "released by the shore station" if self._called_home else "shore link back"
            self._enter(self._base(), f"{why}: {self.route.describe()}")
        self._called_home = snap.link.ret
        if self.state in (RETURN, HOME_HOLD):
            goal = self.home_goal()
            if self.state == RETURN and goal is not None and fix and haversine_m(snap.gps.lat_deg, snap.gps.lon_deg, *goal) <= self.arrive_m:
                self._enter(HOME_HOLD, "home reached: holding")
            # No fix, no way home: stand still. Given the goal, gps_required: false drove along the bow
            # at full speed (navigation.py bow_no_gps): a battery reading 0 % on the stand started the motors.
            planned = replace(snap, waypoint=goal if self.state == RETURN and fix else None, human_target=None)
            return Step(planned, reports, supplies)

        goal_speed = None
        if role is not None:
            # In formation: the boat's place beside the leader instead of a waypoint of the route
            self.formation_goal = self.keeper.goal(snap, snap.leader, role[1], role[2], now) if fix else None
            waypoint = self.formation_goal.point if self.formation_goal else None
            goal_speed = self.formation_goal.speed_mps if self.formation_goal else None
        else:
            self.formation_goal = None
            if fix and self.route.update(snap.gps.lat_deg, snap.gps.lon_deg):
                self.log.info("waypoint reached, now %s", self.route.describe())
            waypoint = self.route.aim(snap.gps.lat_deg, snap.gps.lon_deg, self.aim_m(snap, now)) if fix else self.route.current
        if supplies and self.state == FOLLOW:
            self._ignored.append((now + self.ignore_s, self.follow.position(snap), self.follow.world_deg))
            self.follow.stand_by(snap)
            self._enter(self._base(), f"supplies taken: that person is left alone for {self.ignore_s:.0f} s")
        if self.state == FOLLOW and self._is_claimed(self.follow.position(snap)):
            self.follow.stand_by(snap)
            self._hold = None
            self._enter(self._base(), f"another boat looks after that person (shore station): {self.route.describe()}")
        if role is not None and waypoint is None:
            self._enter(FORMATION, f"in formation behind {role[0]}, not heard: standing still")
            return Step(self.follow.stand_by(snap), reports, supplies)
        if role is None and self.only_on_route and waypoint is None:
            self._enter(IDLE, self.route.describe())
            return Step(self.follow.stand_by(snap), reports, supplies)
        speed_limit = self.leader_speed_mps if leading else None
        picked = self._pick(snap)
        planned, events = self.follow.step(replace(snap, waypoint=waypoint, goal_speed=goal_speed, speed_limit=speed_limit,
                                                   human_target=picked), now)
        if picked is not None and self.follow.phase != FOLLOWING and now - self._why_at >= 5.0:
            self._why_at = now
            self.log.info("a %s person %.1f m off, not followed yet: %d of %d sightings within %.1f s", RISK_NAMES[picked.risk],
                          picked.distance_m, len(self.follow._sightings), self.follow.confirm_frames, self.follow.confirm_s)
        for event in events:
            if event.kind == "found":
                self._risk = self._risk_new = event.risk
                self._risk_count, self._risk_seen = 0, self.follow.target.timestamp
                self._report_at, self._report_pos = now, self.follow.position(snap)
        if self.follow.phase == FOLLOWING and self._held_too_long(snap, now):
            self._ignored.append((now + self.hold_ignore_s, self._hold[1], self._hold[2]))
            planned = replace(self.follow.stand_by(snap), waypoint=waypoint, goal_speed=goal_speed, speed_limit=speed_limit)
            self._hold = None
            self._enter(self._base(), f"{self.max_hold_s:.0f} s with that person and no confirm: left alone for "
                                      f"{self.hold_ignore_s:.0f} s, {self.route.describe()}")
        elif self.follow.phase == FOLLOWING:
            self._enter(FOLLOW, f"following a {RISK_NAMES[self._risk]} person")
        else:
            self._enter(self._base(), ("person lost: " if self.state == FOLLOW else "") + self.route.describe())
        if self.state == FOLLOW:
            reports += self._follow_reports(snap, now)
        return Step(planned, reports, supplies)

    def _held_too_long(self, snap: Snapshot, now: float) -> bool:
        """Following somebody: true once the boat has been with the same person for max_hold_s.
        Lost for a moment (waves, the camera sweeping) and found again within HOLD_FORGET_S, at
        the same place, is the same person: the time spent there runs on."""
        position, world = self.follow.position(snap), self.follow.world_deg
        same = self._hold is not None and now - self._hold_last <= HOLD_FORGET_S and \
            _same(snap, position, world, self._hold[1], self._hold[2], self.ignore_m, 15.0)
        self._hold = (self._hold[0] if same else now, position, world)
        self._hold_last = now
        return self.max_hold_s > 0.0 and now - self._hold[0] >= self.max_hold_s

    def _pressed(self, presses: int) -> bool:
        """The confirm button count rose. The first report (or one lower than before: the F407
        restarted) is only the starting count."""
        if presses < 0:
            return False
        rose = presses > self._presses >= 0
        self._presses = presses
        return rose

    def _is_claimed(self, position: tuple[float, float] | None) -> bool:
        """Within claim_m of a person another boat looks after, or rescued (docs/victim-claim.md)."""
        return position is not None and any(haversine_m(*position, *c) <= self.claim_m for c in self._claimed)

    def _ignored_target(self, snap: Snapshot, target: HumanTarget) -> bool:
        world = (snap.imu.yaw_deg + target.bearing_body_deg) % 360.0
        position = _reckon(snap, world, target.distance_m)
        return self._is_claimed(position) or any(_same(snap, position, world, p, w, self.ignore_m, 15.0) for _, p, w in self._ignored)

    def _pick(self, snap: Snapshot) -> HumanTarget | None:
        """Who to follow: never somebody on a boat or left alone after taking the supplies; the
        highest risk, then the one followed already (by compass bearing), else the nearest."""
        candidates = [t for t in snap.human_targets if t.risk != SAFE and not self._ignored_target(snap, t)]
        if snap.human_targets and not candidates and snap.scan_timestamp - self._why_at >= 5.0:
            # Once in 5 s: why nobody in view is followed (the stand demo stood on PATROL with people in view)
            self._why_at = snap.scan_timestamp
            safe = sum(t.risk == SAFE for t in snap.human_targets)
            claimed = sum(t.risk != SAFE and self._is_claimed(_reckon(snap, (snap.imu.yaw_deg + t.bearing_body_deg) % 360.0, t.distance_m))
                          for t in snap.human_targets)
            self.log.info("%d in view, none followed: %d on a boat (SAFE), %d near a person another boat looks after "
                          "(%d such places held), %d left alone (%d places)", len(snap.human_targets), safe, claimed,
                          len(self._claimed), len(snap.human_targets) - safe - claimed, len(self._ignored))
        if not candidates:
            return None
        if self.follow.target is not None:
            followed = self.follow.world_deg
            return min(candidates, key=lambda t: (-t.risk, abs(signed_angle_deg(snap.imu.yaw_deg + t.bearing_body_deg - followed))))
        return min(candidates, key=lambda t: (-t.risk, t.distance_m))

    def _follow_reports(self, snap: Snapshot, now: float) -> list[Report]:
        """While following: the person's new risk once seen in risk_frames sightings in a row, and
        every report_every_s their position if it moved more than report_moved_m. A higher risk
        goes out at once; a lower one waits for report_every_s since the last report, so a pose
        that flickers between two levels (legs half under water) is not a report every second."""
        target, position = self.follow.target, self.follow.position(snap)
        lat, lon = position if position is not None else (0.0, 0.0)
        if target is not None and target.timestamp > self._risk_seen:
            self._risk_seen = target.timestamp
            if target.risk == self._risk:
                self._risk_count = 0
            else:
                self._risk_count = self._risk_count + 1 if target.risk == self._risk_new else 1
                self._risk_new = target.risk
                due = target.risk > self._risk or now - self._report_at >= self.report_every_s
                if self._risk_count >= self.risk_frames and due:
                    self.log.warning("followed person now %s (was %s)", RISK_NAMES[target.risk], RISK_NAMES[self._risk])
                    self._risk, self._risk_count = target.risk, 0
                    self._report_at, self._report_pos = now, position
                    return [Report(lat, lon, target.confidence, target.risk, "risk")]
        if target is None or now - self._report_at < self.report_every_s:
            return []
        self._report_at = now
        if position is None or (self._report_pos is not None and haversine_m(*position, *self._report_pos) <= self.report_moved_m):
            return []
        self._report_pos = position
        return [Report(lat, lon, target.confidence, self._risk, "moved")]

    # -- for the dashboard, through the F407's diagnostics frame ($HBT, STM32F4/App/diag_frame.h) ---
    @property
    def code(self) -> str:
        """One letter: I idle, P patrol, F follow, R home (shore lost, or called), B home (battery low), H holding
        at home, O in formation."""
        if self.state == RETURN:
            return "B" if self.low_battery else "R"
        return {IDLE: "I", PATROL: "P", FOLLOW: "F", HOME_HOLD: "H", FORMATION: "O"}[self.state]

    @property
    def waypoint_field(self) -> str:
        """"k/n": the waypoint being gone to (1-based, 0 when none) of the n in the route."""
        total = len(self.route.waypoints)
        return f"{self.route.index + 1 if self.route.current is not None else 0}/{total}"

    # -- words for the log and the viewer ---------------------------------------------------
    def describe(self) -> str:
        if self.state == FOLLOW and self.follow.target is not None:
            target = self.follow.target
            return f"FOLLOW {RISK_NAMES[target.risk]} {target.distance_m:.1f} m"
        return f"{self.state} {self.route.describe()}"

    def lines(self, snap: Snapshot) -> list[str]:
        """The viewer's first two status lines: what the boat is doing and why."""
        if self.state == IDLE:
            return [f"IDLE: {self.route.describe()}", "send a route from the dashboard to start (detector off)" if self.only_on_route
                    else "no route: following anybody in view"]
        if self.state == PATROL:
            return [f"PATROL: {self.route.describe()}", "the camera sweeps for people"]
        if self.state == FORMATION:
            role, goal = snap.link.follow, self.formation_goal
            leader = role[0] if role else "?"
            if goal is None:
                return [f"FORMATION behind {leader}", "leader not heard: standing still"]
            return [f"FORMATION behind {leader}: {role[1]:+.0f} m right, {role[2]:.0f} m back",
                    f"{goal.error_m:.1f} m off its place, {goal.speed_mps:.2f} m/s"]
        if self.state == FOLLOW:
            target = self.follow.target
            what = f"{RISK_NAMES[target.risk]} person {target.distance_m:.1f} m away" if target else "person"
            return [f"FOLLOW: {what}", "going to them along the camera's bearing"]
        heard = f"{snap.link.heard_ago_s:.0f} s ago" if snap.link.heard_ago_s >= 0 else "never"
        goal = self.home_goal()
        if self.state == RETURN:
            where = (f"{haversine_m(snap.gps.lat_deg, snap.gps.lon_deg, *goal):.0f} m to home" if goal and snap.gps.fix >= 2
                     else "home unknown: standing still" if goal is None else "home known, no GPS fix")
            why = (f"RETURN: battery {snap.system.battery_pct}%" if self.low_battery else "RETURN: called home" if snap.link.ret
                   else f"RETURN: shore heard {heard}")
            return [why, where]
        if snap.link.ret:
            return ["HOME_HOLD: called home", "holding at home until the shore station releases the boat"]
        return [f"HOME_HOLD: shore heard {heard}", "holding at home until the shore link is back"]
