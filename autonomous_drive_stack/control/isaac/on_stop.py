"""
on_stop.py — companion to on_play.py for the IsaacSimTemplate BootCode hooks.

boot.py calls run(runtime) when you hit Stop. Three jobs, in order of how
annoying it is when they are skipped:

1.  ZERO THE CONTROLS. If the simulation stops with throttle still applied and
    a steering angle held, those values stay on the prim and are whatever the
    next Play starts from. Always leave the vehicle neutral with the brake on.
2.  PRINT THE RESULT. A run you cannot score is a run you did not do. This
    prints the same cross-track statistics tools/verify.py reports, so an Isaac
    run can be compared directly against the bicycle-model run of the same path.
3.  RESTORE THE CAMERA, same as the stock template.

The CSV it writes has the same columns as mila_control's RunLog, so the two can
be plotted together. Divergence between them is the integration; agreement
means PhysX is only adding the dynamics the kinematic model deliberately omits.
"""

import math

import carb.settings
import omni.usd
from omni.kit.viewport.utility import get_active_viewport

PERSPECTIVE_CAMERA_PATH = "/OmniverseKit_Persp"
CAMERA_BINDINGS_SETTING = "/exts/omni.kit.viewport.window/bindings/camera"
LOG_CSV = "/tmp/mila_control_run.csv"


def run(runtime):
    # --- 1. leave the vehicle safe ---------------------------------------
    prim = runtime.get("prim")
    if prim is not None:
        try:
            prim.GetAttribute("physxVehicleController:steer").Set(0.0)
            prim.GetAttribute("physxVehicleController:accelerator").Set(0.0)
            prim.GetAttribute("physxVehicleController:brake0").Set(1.0)
        except Exception as e:                       # noqa: BLE001
            print(f"[mila] could not zero the controls: {e}")

    # --- 2. score the run -------------------------------------------------
    rows = runtime.get("rows") or []
    if rows:
        xte = [r[6] for r in rows]
        n = len(xte)
        rms = math.sqrt(sum(e * e for e in xte) / n)
        mx = max(abs(e) for e in xte)
        signed = sum(xte) / n
        dur = rows[-1][0] - rows[0][0]
        print("[mila] ---------------- run summary ----------------")
        print(f"[mila] {n} steps over {dur:.1f} s "
              f"({n/dur:.0f} Hz effective control rate)" if dur > 0 else
              f"[mila] {n} steps")
        print(f"[mila] cross-track   rms {rms:.3f} m   max {mx:.3f} m   "
              f"mean signed {signed:+.3f} m")
        print("[mila] A large SIGNED mean is corner-cutting or a wrong "
              "reference point.")
        print("[mila] Near-zero signed mean with large rms is oscillation.")
        print("[mila] Mirror-image tracking means STEER_SIGN is wrong.")

        try:
            with open(LOG_CSV, "w") as fh:
                fh.write("t,x,y,yaw,v,steer,xte\n")
                for r in rows:
                    fh.write(",".join(f"{v:.6f}" for v in r) + "\n")
            print(f"[mila] wrote {LOG_CSV}")
        except OSError as e:
            print(f"[mila] could not write {LOG_CSV}: {e}")
    else:
        print("[mila] no control steps were recorded. Either Play was not "
              "running, on_play.run() returned early (check the messages "
              "above), or the vehicle prim was wrong.")

    # --- 3. restore the camera -------------------------------------------
    viewport = runtime.get("viewport") or get_active_viewport()
    if viewport is not None:
        viewport.camera_path = PERSPECTIVE_CAMERA_PATH
    if "camera_bindings" in runtime:
        carb.settings.get_settings().set(
            CAMERA_BINDINGS_SETTING, runtime["camera_bindings"])

    print("[mila] stopped.")
