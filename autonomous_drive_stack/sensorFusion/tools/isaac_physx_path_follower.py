"""Guarded live path follower for the Mila PhysX vehicle in Isaac Sim.

Run this file from Isaac Sim's Script Editor while the calibrated Mila stage is
open.  It subscribes to the *local* ``/path_creation/path`` and converts the
current LiDAR-frame path into a low-speed pure-pursuit steering command.

This is deliberately conservative:

* the controller begins disabled and applies the brake;
* it drives only while ``/localization/ready`` is true;
* it requires a fresh, non-empty path in ``os1_lidar_link``; and
* any missing, stale, invalid, or wrong-frame path immediately brakes.

The manual ``isaac_physx_drive_panel.py`` remains an independent override.  Do
not leave its FORWARD button engaged while path following is enabled.
"""

from __future__ import annotations

import builtins
import math
import time
from dataclasses import dataclass

import omni.kit.app
import omni.ui as ui
import omni.usd


VEHICLE_PATH = "/Mila/Mila_Root"
PATH_TOPIC = "/path_creation/path"
READY_TOPIC = "/localization/ready"
LIDAR_FRAME = "os1_lidar_link"

# This vehicle's body forward (+X) is LiDAR +Y.  A planner point (x_l, y_l)
# is therefore (x_body, y_body) = (y_l, -x_l).
BODY_TO_LIDAR_YAW_RAD = math.pi / 2.0

# Physical vehicle values verified by control/isaac/run_openloop.py.
WHEEL_BASE_M = 2.78
MAX_STEER_RAD = 0.5
LOOKAHEAD_M = 3.0
MAX_STEER_RATE_RADPS = math.radians(80.0)
MAX_THROTTLE = 0.155
STOP_BRAKE = 0.55
PATH_TIMEOUT_S = 0.75
MIN_PATH_POINTS = 3


@dataclass
class LatestPath:
    frame_id: str = ""
    points_lidar: list[tuple[float, float]] | None = None
    received_at: float = 0.0


def _normalise_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


class PathFollower:
    def __init__(self) -> None:
        # Import ROS packages only after Isaac has loaded its ROS 2 bridge.  A
        # clear runtime message is much more useful than failing on module load
        # before the Script Editor can display a panel.
        try:
            import rclpy
            from nav_msgs.msg import Path
            from std_msgs.msg import Bool
        except ImportError as error:
            raise RuntimeError(
                "Isaac Sim's ROS 2 Python packages are unavailable. Enable "
                "the ROS 2 Bridge extension, then re-run this script. "
                f"Original import error: {error}"
            ) from error

        self.rclpy = rclpy
        self.Path = Path
        self.Bool = Bool
        if not rclpy.ok():
            rclpy.init(args=None)
        self.node = rclpy.create_node("mila_physx_path_follower")
        self.latest_path = LatestPath()
        self.localization_ready = False
        self.enabled = False
        self.last_update_at = time.monotonic()
        self.last_steer_rad = 0.0
        self.status = "disabled — brake applied"

        self.node.create_subscription(Path, PATH_TOPIC, self._on_path, 1)
        self.node.create_subscription(Bool, READY_TOPIC, self._on_ready, 1)

        stage = omni.usd.get_context().get_stage()
        self.vehicle = stage.GetPrimAtPath(VEHICLE_PATH)
        if not self.vehicle.IsValid():
            self.node.destroy_node()
            raise RuntimeError(f"PhysX vehicle not found at {VEHICLE_PATH}")
        for name in ("physxVehicleController:steer",
                     "physxVehicleController:accelerator",
                     "physxVehicleController:brake0"):
            if not self.vehicle.GetAttribute(name).IsValid():
                self.node.destroy_node()
                raise RuntimeError(f"{VEHICLE_PATH} is missing {name}")

        self._brake("disabled — brake applied")
        self.subscription = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(
            self._on_update, name="Mila guarded live path follower"
        )

    # ROS callbacks only copy messages.  Stage/PhysX writes remain on Isaac's
    # update thread below.
    def _on_path(self, message) -> None:
        self.latest_path = LatestPath(
            frame_id=message.header.frame_id,
            points_lidar=[(float(p.pose.position.x), float(p.pose.position.y))
                          for p in message.poses],
            received_at=time.monotonic(),
        )

    def _on_ready(self, message) -> None:
        self.localization_ready = bool(message.data)

    def _set_command(self, throttle: float, steer_rad: float, brake: float) -> None:
        normalised_steer = max(-1.0, min(1.0, steer_rad / MAX_STEER_RAD))
        self.vehicle.GetAttribute("physxVehicleController:steer").Set(float(normalised_steer))
        self.vehicle.GetAttribute("physxVehicleController:accelerator").Set(
            float(max(0.0, min(1.0, throttle))))
        self.vehicle.GetAttribute("physxVehicleController:brake0").Set(
            float(max(0.0, min(1.0, brake))))

    def _brake(self, reason: str) -> None:
        self._set_command(0.0, 0.0, STOP_BRAKE)
        self.last_steer_rad = 0.0
        self.status = reason

    def enable(self) -> None:
        self.enabled = True
        self.status = "enabled — waiting for a fresh safe path"
        print("Mila path follower enabled. It will drive only on a fresh path and ready localization.")

    def disable(self) -> None:
        self.enabled = False
        self._brake("disabled — brake applied")
        print("Mila path follower disabled; brakes applied.")

    @staticmethod
    def _point_in_body(point_lidar: tuple[float, float]) -> tuple[float, float]:
        # Equivalent to rotation by -BODY_TO_LIDAR_YAW_RAD.
        x_lidar, y_lidar = point_lidar
        return y_lidar, -x_lidar

    def _lookahead_in_body(self) -> tuple[float, float] | None:
        points = [self._point_in_body(point) for point in self.latest_path.points_lidar or []]
        # A local planner path starts at the rear axle.  Ignore any points that
        # are behind the chassis; reversing is intentionally out of scope.
        forward = [point for point in points if point[0] > 0.15]
        if not forward:
            return None
        for point in forward:
            if math.hypot(*point) >= LOOKAHEAD_M:
                return point
        return forward[-1]

    def _on_update(self, _event) -> None:
        # rclpy callbacks must be serviced on the GUI/update thread in this
        # small Script Editor utility.  timeout=0 keeps rendering responsive.
        try:
            self.rclpy.spin_once(self.node, timeout_sec=0.0)
        except Exception as error:  # never let an executor error leave throttle set
            self.disable()
            self.status = f"ROS executor error: {error}"
            print(f"Mila path follower stopped: {self.status}")
            return

        now = time.monotonic()
        dt = max(0.0, min(0.1, now - self.last_update_at))
        self.last_update_at = now
        if not self.enabled:
            return
        if not self.localization_ready:
            self._brake("waiting: localization is not ready")
            return
        path = self.latest_path
        age = now - path.received_at
        if path.frame_id != LIDAR_FRAME:
            self._brake(f"waiting: expected {LIDAR_FRAME!r}, got {path.frame_id!r}")
            return
        if path.points_lidar is None or len(path.points_lidar) < MIN_PATH_POINTS:
            self._brake("waiting: no usable planner path")
            return
        if age > PATH_TIMEOUT_S:
            self._brake(f"waiting: path is stale ({age:.2f} s)")
            return

        goal = self._lookahead_in_body()
        if goal is None:
            self._brake("path has no forward point; braking")
            return
        x_body, y_body = goal
        distance = math.hypot(x_body, y_body)
        if distance < 0.20:
            self._brake("path goal is too close; braking")
            return

        # Pure pursuit for a vehicle whose rear axle is at (0, 0), facing +X.
        steer_raw = math.atan(WHEEL_BASE_M * 2.0 * y_body / (distance * distance))
        steer_raw = max(-MAX_STEER_RAD, min(MAX_STEER_RAD, steer_raw))
        steer_delta = MAX_STEER_RATE_RADPS * dt
        steer = max(self.last_steer_rad - steer_delta,
                    min(self.last_steer_rad + steer_delta, steer_raw))
        self.last_steer_rad = steer
        self._set_command(MAX_THROTTLE, steer, 0.0)
        self.status = (f"following: goal body x={x_body:.2f}, y={y_body:.2f} m; "
                       f"steer={math.degrees(steer):+.1f} deg; path age={age:.2f} s")

    def close(self) -> None:
        self.disable()
        try:
            self.subscription.unsubscribe()
        except AttributeError:
            pass
        self.node.destroy_node()


old_follower = getattr(builtins, "mila_physx_path_follower", None)
if old_follower is not None:
    old_follower.close()
old_window = getattr(builtins, "mila_physx_path_follower_window", None)
if old_window is not None:
    old_window.visible = False
old_status_subscription = getattr(builtins, "mila_physx_path_follower_status_subscription", None)
if old_status_subscription is not None:
    try:
        old_status_subscription.unsubscribe()
    except AttributeError:
        pass

try:
    follower = PathFollower()
except Exception as error:
    print(f"ERROR: Mila path follower was not started: {error}")
else:
    status_model = ui.SimpleStringModel(follower.status)

    def refresh_status() -> None:
        status_model.set_value(follower.status)

    def enable() -> None:
        follower.enable()
        refresh_status()

    def disable() -> None:
        follower.disable()
        refresh_status()

    # The path follower runs its ROS callbacks on Isaac's update stream.  Use
    # a separate lightweight update callback for the panel so its status is a
    # live report, rather than the text that happened to be present when the
    # Enable button was clicked.
    def refresh_status_from_update(_event) -> None:
        status_model.set_value(follower.status)

    window = ui.Window("Mila Follow Planned Path", width=420, height=210)
    with window.frame:
        with ui.VStack(spacing=8, height=0):
            ui.Label("Guarded live pure-pursuit", height=24)
            ui.Label("Start Isaac Play, then enable. Disable / brake is the manual override.",
                     word_wrap=True)
            with ui.HStack(spacing=8, height=38):
                ui.Button("ENABLE FOLLOW PATH", clicked_fn=enable)
                ui.Button("DISABLE / BRAKE", clicked_fn=disable)
            ui.Label("Status:", height=18)
            ui.StringField(status_model, height=42, multiline=True, read_only=True)
            ui.Button("REFRESH STATUS", height=28, clicked_fn=refresh_status)

    builtins.mila_physx_path_follower = follower
    builtins.mila_physx_path_follower_window = window
    builtins.mila_physx_path_follower_status_subscription = (
        omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(
            refresh_status_from_update, name="Mila path follower panel status"
        )
    )
    print("Mila Follow Planned Path panel ready. Starts disabled with brakes applied.")
