"""Small manual PhysX driving panel for the active Isaac Sim GUI stage.

Run this file from Isaac Sim's Script Editor, not from a normal shell.  The
panel controls the live Mila vehicle's PhysX controller attributes; it never
edits transforms, so sensor and odometry output remain physically coherent.

Re-running the script replaces the previous panel safely.
"""

from __future__ import annotations

import builtins

import omni.ui as ui
import omni.usd


VEHICLE_PATH = "/Mila/Mila_Root"
THROTTLE = 0.08
TURN = 0.30  # Normalized PhysX steering command; positive was verified left.
STOP_BRAKE = 0.45


old_window = getattr(builtins, "mila_physx_drive_panel", None)
if old_window is not None:
    old_window.visible = False

stage = omni.usd.get_context().get_stage()
vehicle = stage.GetPrimAtPath(VEHICLE_PATH)


def attribute(name: str):
    value = vehicle.GetAttribute(name)
    if not value.IsValid():
        raise RuntimeError(f"{VEHICLE_PATH} is missing {name}")
    return value


def command(label: str, throttle: float, steer: float, brake: float) -> None:
    """Apply one persistent command; PhysX consumes it while Play is active."""
    attribute("physxVehicleController:steer").Set(float(steer))
    attribute("physxVehicleController:accelerator").Set(float(throttle))
    attribute("physxVehicleController:brake0").Set(float(brake))
    print(f"PhysX drive panel: {label} (throttle={throttle:.2f}, steer={steer:.2f}, brake={brake:.2f})")


if not vehicle.IsValid():
    print(f"ERROR: PhysX vehicle not found at {VEHICLE_PATH}")
else:
    try:
        for required in ("physxVehicleController:steer", "physxVehicleController:accelerator",
                         "physxVehicleController:brake0"):
            attribute(required)
    except RuntimeError as error:
        print(f"ERROR: {error}")
    else:
        window = ui.Window("Mila PhysX Drive", width=330, height=250)
        with window.frame:
            with ui.VStack(spacing=8, height=0):
                ui.Label("Manual PhysX controls", height=24)
                ui.Label("Start Isaac Play, then click a drive mode. STOP brakes.", word_wrap=True)
                ui.Button("FORWARD", height=38,
                          clicked_fn=lambda: command("forward", THROTTLE, 0.0, 0.0))
                with ui.HStack(spacing=8, height=40):
                    ui.Button("FORWARD LEFT", clicked_fn=lambda: command(
                        "forward-left", THROTTLE, TURN, 0.0))
                    ui.Button("FORWARD RIGHT", clicked_fn=lambda: command(
                        "forward-right", THROTTLE, -TURN, 0.0))
                ui.Button("STRAIGHT / COAST", height=34,
                          clicked_fn=lambda: command("coast", 0.0, 0.0, 0.0))
                ui.Button("STOP / BRAKE", height=38,
                          clicked_fn=lambda: command("stop", 0.0, 0.0, STOP_BRAKE))
                ui.Label("Re-run this script to replace or restore the panel.", word_wrap=True)

        builtins.mila_physx_drive_panel = window
        builtins.mila_physx_drive_command = command
        print("Mila PhysX Drive panel ready: FORWARD, FORWARD LEFT, FORWARD RIGHT, STOP / BRAKE.")
