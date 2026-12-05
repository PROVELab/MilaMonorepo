"""
Pure Pursuit lateral controller.

The whole algorithm is one picture: pick a point on the path a fixed distance
ahead, then steer along the unique circular arc through the car's position and
that point. Everything below is bookkeeping around that idea.

    With the goal expressed in the vehicle frame as (x_v, y_v):

        kappa = 2 * y_v / ld^2                 curvature of that arc
        delta = atan(L * kappa)                steering angle for wheelbase L

Four details decide whether an implementation works or merely runs:

1.  THE REFERENCE POINT IS THE REAR AXLE. Not the centre of mass, not the front
    axle. The derivation puts the vehicle frame's origin at the rear axle,
    because that is the point whose velocity is always along the body x-axis in
    a bicycle model. Use the CG and the car runs with a persistent cross-track
    bias that looks like a tuning problem and isn't.

2.  LOOKAHEAD MUST SCALE WITH SPEED. A fixed ld that is stable at 2 m/s
    oscillates at 8 m/s; one smooth at 8 m/s cuts every corner at 2 m/s.

3.  THE GOAL SEARCH MUST BE FORWARD-ONLY AND BOUNDED. Forward-only stops a
    self-crossing path jumping branches. Bounded stops a closed path matching
    its own endpoint and declaring itself finished immediately. See path.py.

4.  THE ACTUATOR HAS LIMITS. Maximum angle and maximum slew rate. Without them
    you get a controller that is perfect in simulation and saturates on the car.

Known, expected behaviour — be able to state this when asked: Pure Pursuit CUTS
CORNERS. It carries a steady-state cross-track error that grows with ld and with
curvature. That is inherent to the geometry, not a bug, and it is one of the
reasons the team wants MPC.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Tuple

import numpy as np

from .path import Path


@dataclass
class PurePursuitConfig:
    wheel_base: float = 2.78         # Mila, from mila_vehicle.usd
    cg_to_rear_axle: float = 1.251   # m — see PurePursuit.rear_axle()

    # ld = k*v clamped to [ld_min, ld_max]. RE-TUNED for the real 2.78 m
    # wheelbase; the earlier 0.35 / 1.5 m was fitted to a 1.6 m placeholder car
    # and is unstable here. A longer car needs a longer lookahead: see the
    # stability map in tools/plots.py, which is measured, not assumed.
    # Measured, not chosen: the stability boundary on a straight line started
    # 3 m off sits at ld = 1.5 m up to 4 m/s, 2.0 m at 6-8, 3.0 m at 10-12.
    # ld_min = 3.0 therefore clears it at every speed tested on its own, and
    # k = 0.45 keeps >= 1.0 m of margin above the boundary all the way to
    # 12 m/s while still giving 0.28 m RMS on the slalom.
    k_lookahead: float = 0.45        # s
    ld_min: float = 3.0              # m
    ld_max: float = 15.0             # m

    max_steer: float = 0.5           # rad = 28.65 deg, from the USD
    max_steer_rate: float = math.radians(120.0)   # not in the USD — assumption
    goal_tolerance: float = 1.5      # m, scaled with the larger vehicle
    end_reached_m: float = 0.3       # m: path end this close ahead (or behind) = exhausted


@dataclass
class PurePursuitState:
    last_index: int = 0        # index of the GOAL point (ld ahead)
    last_nearest: int = 0      # index of the NEAREST point (at the car)
    last_steer: float = 0.0
    finished: bool = False
    exhausted: bool = False    # no path left ahead; caller must brake


@dataclass
class PurePursuitDebug:
    goal_xy: Optional[np.ndarray]
    goal_index: int
    lookahead: float
    curvature: float
    steer_raw: float
    steer_cmd: float
    alpha: float
    cross_track: float


class PurePursuit:
    def __init__(self, path: Path, cfg: Optional[PurePursuitConfig] = None):
        self.path = path
        self.cfg = cfg or PurePursuitConfig()
        self.state = PurePursuitState()

    def lookahead_for_speed(self, v: float) -> float:
        return float(np.clip(self.cfg.k_lookahead * abs(v),
                             self.cfg.ld_min, self.cfg.ld_max))

    def rear_axle(self, x: float, y: float, yaw: float,
                  from_cg: bool = False) -> Tuple[float, float]:
        """Convert a CG pose to the rear-axle pose the geometry expects.

        Needed when the state estimate is at the centre of mass, which Isaac's
        rigid-body root is. Mila's CoM is NOT at the wheelbase midpoint — the
        USD puts it at x = -0.139 with the rear axle at x = -1.39, so the
        offset is 1.251 m, not 1.39 m. Getting this wrong puts a fixed 14 cm
        bias into every pose the controller sees.
        """
        if not from_cg:
            return x, y
        d = self.cfg.cg_to_rear_axle
        return x - d * math.cos(yaw), y - d * math.sin(yaw)

    def step(self, x: float, y: float, yaw: float, v: float, dt: float
             ) -> Tuple[float, PurePursuitDebug]:
        """One control cycle. (x, y, yaw) is the REAR AXLE pose in the world
        frame, v is forward speed in m/s, dt the control period in seconds."""
        cfg, st = self.cfg, self.state
        ld = self.lookahead_for_speed(v)
        goal, gi = self.path.lookahead_point(x, y, ld, start=st.last_index)

        # Cross-track error is measured from the NEAREST point, tracked
        # separately from the goal index.
        #
        # This was a real bug, and it inflated every Pure Pursuit number in the
        # report by 7x to 680x. The old code passed `st.last_index` — the index
        # of the GOAL, which sits ld metres ahead of the car. nearest_index()
        # searches forward only, so starting it ahead of the car makes it
        # unable to find the point actually beside the car, and it returns the
        # distance to something several metres up the path instead.
        #
        # It was caught by a contradiction in our own results: the analytic
        # check said steering matched atan(L/R) to 4e-5 deg on a circle, while
        # the error metric said 0.285 m. Both cannot be true — exact steering
        # for radius R means the car IS on radius R. The error metric was wrong.
        st.last_nearest = self.path.nearest_index(x, y, start=st.last_nearest)
        xte = self.path.cross_track_error(x, y, start=st.last_nearest)

        # Path exhausted. Hold the last command and flag it rather than inventing
        # a goal — whoever owns the speed loop needs to know to stop.
        #
        # "Finished" needs BOTH conditions. Proximity alone is wrong on a closed
        # path, whose end sits on its start: the car is within tolerance before
        # it has gone anywhere. Requiring the search to have walked to the end of
        # the array distinguishes "arrived" from "hasn't left yet".
        if goal is None:
            end = self.path.xy[-1]
            to_end = end - np.array([x, y])
            near_end = float(np.linalg.norm(to_end)) < cfg.goal_tolerance
            walked_to_end = st.last_index >= len(self.path.xy) - 2
            if near_end and walked_to_end:
                st.finished = True
            # Less than ld of path left, but its end is still in front of the
            # car: aim at the end point itself. Without this a planner's final
            # approach (a path shorter than ld) is "used up" the moment it
            # arrives, and the car stops short of a goal it could reach.
            ahead = float(to_end[0] * math.cos(yaw) + to_end[1] * math.sin(yaw))
            side = float(-to_end[0] * math.sin(yaw) + to_end[1] * math.cos(yaw))
            d2 = ahead * ahead + side * side
            # Only if Mila can actually turn through it; otherwise she would
            # orbit an end point that sits inside her turning circle.
            reachable = d2 > 1e-9 and 2.0 * abs(side) / d2 <= math.tan(cfg.max_steer) / cfg.wheel_base
            if ahead > cfg.end_reached_m and reachable:
                goal, gi = end, len(self.path.xy) - 1
            else:
                # No path left ahead: the car reached or missed the end, or a
                # local plan ran out before the next one came in. Holding
                # last_steer with the throttle on drives the car in a circle,
                # so flag it and let whoever owns the speed loop brake.
                st.exhausted = True
                return st.last_steer, PurePursuitDebug(
                    None, len(self.path.xy) - 1, ld, 0.0,
                    st.last_steer, st.last_steer, 0.0, xte)

        st.exhausted = False
        st.last_index = gi

        # World -> vehicle frame; rotating by -yaw puts the body x-axis forward.
        dx, dy = goal[0] - x, goal[1] - y
        cy, sy = math.cos(yaw), math.sin(yaw)
        x_v = dx * cy + dy * sy
        y_v = -dx * sy + dy * cy
        alpha = math.atan2(y_v, x_v)

        # Use the TRUE distance to the goal, not the requested ld: the goal is
        # the first path point AT LEAST ld away, so on a coarse path it can be
        # noticeably further and the curvature would come out wrong.
        ld_actual = math.hypot(x_v, y_v)
        curvature = 2.0 * y_v / (ld_actual ** 2) if ld_actual > 1e-6 else 0.0
        steer_raw = math.atan(cfg.wheel_base * curvature)

        steer = float(np.clip(steer_raw, -cfg.max_steer, cfg.max_steer))
        max_delta = cfg.max_steer_rate * dt
        steer = float(np.clip(steer, st.last_steer - max_delta,
                              st.last_steer + max_delta))
        st.last_steer = steer

        return steer, PurePursuitDebug(goal, gi, ld, curvature,
                                       steer_raw, steer, alpha, xte)

    def reset(self) -> None:
        self.state = PurePursuitState()

    def set_path(self, path: Path) -> None:
        """Swap in a new reference from the planner while driving.

        Search indices point into the OLD path, so they restart at 0. The last
        steering command is kept so the rate limiter doesn't see a jump to
        centre. The new path must start at or just behind the car, since the
        nearest point search only looks forward.
        """
        last = self.state.last_steer
        self.path = path
        self.state = PurePursuitState(last_steer=last)


def analytic_steer_for_radius(wheel_base: float, radius: float) -> float:
    """delta = atan(L / R): the exact steering angle a kinematic bicycle needs to
    hold a circle of radius R. The known answer tools/verify.py checks against."""
    return math.atan(wheel_base / radius)
