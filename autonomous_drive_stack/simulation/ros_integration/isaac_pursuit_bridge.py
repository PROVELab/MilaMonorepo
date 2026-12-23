# Paste into the Isaac Sim Script Editor and run with the timeline stopped.
# Set ENABLE = False and run again while stopped to restore the stock drive graph.
ENABLE = True
STEER_SIGN = 1.0

import math
import socket
import struct
import time

import omni.graph.core as og
import omni.kit.app
import omni.timeline
import omni.usd
from pxr import Sdf, Usd

PACKET = struct.Struct("!4sQddd")
ADDRESS = ("127.0.0.1", 17436)
WATCHDOG_NS = 350_000_000
BRAKE = (0.0, 0.0, 1.0)


class MilaPursuitBridge:
    def __init__(self):
        self.timeline = omni.timeline.get_timeline_interface()
        self.context = omni.usd.get_context()
        self.stage = self.context.get_stage()
        if not self.stage or self.stage.GetRootLayer().GetDisplayName() != "Map.usda":
            raise RuntimeError("Open the integration Map.usda first.")
        self.vehicle = self.stage.GetPrimAtPath("/Mila/Mila_Root")
        self.graph = og.get_graph_by_path("/MilaDriveTestGraph")
        if not self.vehicle or self.graph is None or not self.graph.is_valid():
            raise RuntimeError("Missing Mila vehicle or original drive graph.")

        self.was_disabled = self.graph.is_disabled()
        self.attributes = [
            self.vehicle.GetAttribute("physxVehicleController:" + name)
            for name in ("steer", "accelerator", "brake0", "brake1")
        ]
        if not all(self.attributes):
            raise RuntimeError("Could not resolve the four Mila drive inputs.")
        angle = None
        for name in ("physxVehicleAckermannSteering:maxSteerAngle",
                     "physxVehicleSteering:maxSteerAngle"):
            attr = self.vehicle.GetAttribute(name)
            if attr and attr.Get() not in (None, 0):
                angle = float(attr.Get())
                break
        if angle is None or not math.isfinite(angle) or abs(angle) < 1e-6:
            raise RuntimeError("Mila has no authored maximum steering angle.")
        self.max_steer = angle
        self.steer_sign = STEER_SIGN
        if self.steer_sign not in (-1.0, 1.0):
            raise ValueError("STEER_SIGN must be 1.0 or -1.0.")

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.layer = None
        self.subscription = None
        self.last_write = None
        self.command = BRAKE
        self.last_stamp = 0
        self.play_edge = 0
        self.was_playing = False

        try:
            self.sock.bind(ADDRESS)
            self.sock.setblocking(False)
            self.layer = Sdf.Layer.CreateAnonymous("MilaPursuitControls.usda")
            self.stage.GetSessionLayer().subLayerPaths.insert(0, self.layer.identifier)
            self.graph.set_disabled(True)
            if not self.graph.is_disabled():
                raise RuntimeError("Could not disable the stock drive graph.")
            self.apply(BRAKE)
            stream = omni.kit.app.get_app().get_update_event_stream()
            self.subscription = stream.create_subscription_to_pop(
                self.update, name="Mila Pure Pursuit actuator bridge")
        except Exception:
            self.close()
            raise
        print(f"Pure Pursuit bridge ready on {ADDRESS[0]}:{ADDRESS[1]}. Brake held.")
        print(f"Mila max steer is {self.max_steer:+.3f} rad; steer sign is {self.steer_sign:+.0f}.")

    def apply(self, controls):
        steer, throttle, brake = controls
        normalized = max(-1.0, min(1.0, self.steer_sign * steer / self.max_steer))
        values = (normalized, throttle, brake, brake)
        if values == self.last_write:
            return
        with Usd.EditContext(self.stage, Usd.EditTarget(self.layer)):
            for attr, value in zip(self.attributes, values):
                if not attr.Set(float(value)):
                    raise RuntimeError(f"Could not write {attr.GetName()}")
        self.last_write = values

    def update(self, _event):
        if self.context.get_stage() != self.stage:
            self.close()
            return

        now = time.monotonic_ns()
        playing = self.timeline.is_playing()
        if playing and not self.graph.is_disabled():
            self.timeline.stop()
            self.apply(BRAKE)
            print("Pure Pursuit stopped Isaac because the stock drive graph was re-enabled.")
            return
        if playing and not self.was_playing:
            self.play_edge = now
            self.last_stamp = 0
            self.command = BRAKE
        self.was_playing = playing

        for _ in range(32):
            try:
                data, peer = self.sock.recvfrom(256)
            except BlockingIOError:
                break
            if not playing or peer[0] != ADDRESS[0] or len(data) != PACKET.size:
                continue
            tag, stamp, steer, throttle, brake = PACKET.unpack(data)
            if (tag != b"MPP1" or stamp < max(self.play_edge, self.last_stamp)
                    or not 0 <= now - stamp <= WATCHDOG_NS):
                continue
            if (not all(math.isfinite(v) for v in (steer, throttle, brake))
                    or abs(steer) > 0.5 or not 0.0 <= throttle <= 0.28
                    or not 0.0 <= brake <= 1.0):
                continue
            self.command = (steer, 0.0 if brake > 0.0 else throttle, brake)
            self.last_stamp = stamp

        if playing and self.last_stamp and now - self.last_stamp <= WATCHDOG_NS:
            self.apply(self.command)
        else:
            self.apply(BRAKE)

    def close(self):
        self.subscription = None
        self.sock.close()
        if self.layer is not None:
            layers = self.stage.GetSessionLayer().subLayerPaths
            if self.layer.identifier in layers:
                layers.remove(self.layer.identifier)
            self.layer = None
        if self.graph.is_valid():
            self.graph.set_disabled(self.was_disabled)


if not omni.timeline.get_timeline_interface().is_stopped():
    raise RuntimeError("Click Stop before installing or removing the Pursuit bridge.")

previous = globals().get("_mila_pursuit_bridge")
if previous is not None:
    previous.close()
_mila_pursuit_bridge = MilaPursuitBridge() if ENABLE else None
if not ENABLE:
    print("Pure Pursuit bridge removed; original drive graph restored.")
