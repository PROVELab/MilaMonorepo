"""Add the simulation-localization ROS publishers to the open Isaac stage.

Run this *inside Isaac Sim's Script Editor* after opening Prove_sim.usd:

    exec(compile(open(
        "/home/USER/MilaMonorepo/autonomous_drive_stack/simulation/isaac_sim/"
        "setup_localization_publishers.py"
    ).read(), "setup_localization_publishers.py", "exec"))

The script does not overwrite Prove_sim.usd.  It exports a sibling stage named
Prove_sim_localization.usda, prints its exact path, and leaves that modified
stage open in memory.  Open the exported file on future runs.

It is written for Isaac Sim 6.1, matching the ROS graph node types used by
PR 38.  ROS_DOMAIN_ID is read from the Isaac Sim process environment, so start
Isaac through the normal fusion launcher.
"""

from __future__ import annotations

import os
import builtins
from pathlib import Path

import numpy as np
import omni.graph.core as og
import omni.usd
from isaacsim.sensors.experimental.physics import IMU, IMUSensor
from pxr import Sdf, Usd, UsdPhysics


# Prefer the real vehicle in Prove_sim_physics.usda.  The fallback keeps this
# script compatible with the original Prove_sim.usd scene.
PHYSX_CAR_PATH = "/Mila/Mila_Root"
LEGACY_CAR_PATH = "/Root/Car"
# Keep these as top-level Action Graphs. Isaac's graph controller reliably
# creates a graph at the stage root, while some Isaac 6.x builds reject a
# newly-created graph nested below an ordinary Xform.
GROUND_TRUTH_GRAPH = "/GroundTruthOdometryGraph"
IMU_GRAPH = "/ROS_IMU"
IMU_NAME = "localization_imu"
ODOMETRY_TOPIC = "/ground_truth/odom"
IMU_TOPIC = "/imu"

# A newly exported or manually assembled USD can have its start and end at the
# same time code.  Isaac then loops one frame, so simulation time never
# advances and time-dependent sensors/controllers appear to freeze.
DEFAULT_TIMELINE_END = 1_000_000


def fail(message: str) -> None:
    raise RuntimeError(f"Localization publisher setup: {message}")


def find_vehicle(stage: Usd.Stage) -> Usd.Prim:
    for path in (PHYSX_CAR_PATH, LEGACY_CAR_PATH):
        car = stage.GetPrimAtPath(path)
        if car.IsValid():
            return car
    fail(
        f"neither physics vehicle {PHYSX_CAR_PATH} nor legacy vehicle "
        f"{LEGACY_CAR_PATH} was found"
    )


def find_rigid_body(car: Usd.Prim) -> Usd.Prim:
    """Find the physics body below the visual car prim used by this scene."""
    for prim in Usd.PrimRange(car):
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            return prim
    fail(
        f"{car.GetPath()} has no descendant with UsdPhysics.RigidBodyAPI. "
        "The car must be a physics body before an Isaac IMU can be attached."
    )


def remove_if_present(stage: Usd.Stage, path: str) -> None:
    if stage.GetPrimAtPath(path).IsValid():
        stage.RemovePrim(path)


def ensure_playable_timeline(stage: Usd.Stage) -> None:
    """Give an untimed stage a long, ordinary playback range.

    Preserve intentional timelines; only repair the invalid/equal-endpoint
    case that Isaac reports as a single-frame loop.
    """
    if stage.GetEndTimeCode() <= stage.GetStartTimeCode():
        stage.SetStartTimeCode(0.0)
        stage.SetEndTimeCode(DEFAULT_TIMELINE_END)
        stage.SetTimeCodesPerSecond(60.0)
        print(
            "Repaired stage timeline: start=0, "
            f"end={DEFAULT_TIMELINE_END}, timeCodesPerSecond=60"
        )


def create_imu_sensor(stage: Usd.Stage, rigid_body: Usd.Prim) -> str:
    """Create a registered Isaac 6 physics IMU on the rigid body."""
    sensor_path = f"{rigid_body.GetPath()}/{IMU_NAME}"
    remove_if_present(stage, sensor_path)

    # In Isaac Sim 6, merely authoring an IsaacImuSensor prim leaves the
    # sensor backend unregistered: the graph/topic exists but produces no
    # samples.  Create it through the experimental physics API instead.
    # Keep the Python wrapper alive for the rest of this Isaac session.
    runtime_sensor = IMUSensor(
        IMU.create(
            sensor_path,
            translations=np.array([[0.0, 0.0, 0.0]]),
            orientations=np.array([[1.0, 0.0, 0.0, 0.0]]),
            linear_acceleration_filter_size=1,
            angular_velocity_filter_size=1,
            orientation_filter_size=1,
        )
    )
    builtins.prove_localization_runtime_imu = runtime_sensor
    return sensor_path


def create_ground_truth_graph(stage: Usd.Stage, rigid_body: Usd.Prim) -> None:
    """Publish the chassis truth on a fixed-port nav_msgs/Odometry publisher."""
    remove_if_present(stage, GROUND_TRUTH_GRAPH)
    keys = og.Controller.Keys
    og.Controller.edit(
        {"graph_path": GROUND_TRUTH_GRAPH, "evaluator_name": "execution"},
        {
            keys.CREATE_NODES: [
                ("Playback", "omni.graph.action.OnPlaybackTick"),
                ("SimulationTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                ("Context", "isaacsim.ros2.bridge.ROS2Context"),
                ("ComputeOdometry", "isaacsim.core.nodes.IsaacComputeOdometry"),
                ("Publisher", "isaacsim.ros2.bridge.ROS2PublishOdometry"),
            ],
            keys.SET_VALUES: [
                ("Context.inputs:useDomainIDEnvVar", True),
                ("ComputeOdometry.inputs:chassisPrim", [Sdf.Path(rigid_body.GetPath())]),
                ("Publisher.inputs:topicName", ODOMETRY_TOPIC),
                ("Publisher.inputs:odomFrameId", "world"),
                ("Publisher.inputs:chassisFrameId", "base_link"),
                ("Publisher.inputs:publishRawVelocities", True),
                ("Publisher.inputs:queueSize", 10),
            ],
            keys.CONNECT: [
                ("Playback.outputs:tick", "ComputeOdometry.inputs:execIn"),
                ("ComputeOdometry.outputs:execOut", "Publisher.inputs:execIn"),
                ("ComputeOdometry.outputs:angularVelocity", "Publisher.inputs:angularVelocity"),
                ("ComputeOdometry.outputs:linearVelocity", "Publisher.inputs:linearVelocity"),
                ("ComputeOdometry.outputs:orientation", "Publisher.inputs:orientation"),
                ("ComputeOdometry.outputs:position", "Publisher.inputs:position"),
                ("SimulationTime.outputs:simulationTime", "Publisher.inputs:timeStamp"),
                ("Context.outputs:context", "Publisher.inputs:context"),
            ],
        },
    )


def create_imu_graph(stage: Usd.Stage, sensor_path: str) -> None:
    """Publish the attached Isaac IMU as sensor_msgs/Imu on /imu."""
    remove_if_present(stage, IMU_GRAPH)
    keys = og.Controller.Keys
    og.Controller.edit(
        {"graph_path": IMU_GRAPH, "evaluator_name": "execution"},
        {
            keys.CREATE_NODES: [
                # The Isaac Sim IMU reference graph is driven once per
                # playback update, then throttled by this gate.  In contrast,
                # OnPhysicsStep can be absent for some imported vehicle
                # stages even while the timeline and odometry graph run.
                ("Playback", "omni.graph.action.OnPlaybackTick"),
                ("Gate", "isaacsim.core.nodes.IsaacSimulationGate"),
                ("ReadImu", "isaacsim.sensors.physics.IsaacReadIMU"),
                # Keep every ROS source on Isaac's shared simulation clock:
                # odometry, point clouds, object grid, and this IMU must be
                # comparable by header stamp downstream.
                ("SimulationTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                ("Context", "isaacsim.ros2.bridge.ROS2Context"),
                ("Publisher", "isaacsim.ros2.bridge.ROS2PublishImu"),
            ],
            keys.CONNECT: [
                ("Playback.outputs:tick", "Gate.inputs:execIn"),
                ("Gate.outputs:execOut", "ReadImu.inputs:execIn"),
                ("ReadImu.outputs:execOut", "Publisher.inputs:execIn"),
                ("ReadImu.outputs:linAcc", "Publisher.inputs:linearAcceleration"),
                ("ReadImu.outputs:angVel", "Publisher.inputs:angularVelocity"),
                ("ReadImu.outputs:orientation", "Publisher.inputs:orientation"),
                ("SimulationTime.outputs:simulationTime", "Publisher.inputs:timeStamp"),
                ("Context.outputs:context", "Publisher.inputs:context"),
            ],
            keys.SET_VALUES: [
                ("Context.inputs:useDomainIDEnvVar", True),
                ("Gate.inputs:step", 1),
                ("ReadImu.inputs:readGravity", True),
                # Publish the sensor's measured sample rather than relabeling
                # a cached latest sample on every render tick.
                ("ReadImu.inputs:useLatestData", False),
                ("Publisher.inputs:frameId", "imu_link"),
                ("Publisher.inputs:topicName", IMU_TOPIC),
                ("Publisher.inputs:queueSize", 10),
                ("Publisher.inputs:publishAngularVelocity", True),
                ("Publisher.inputs:publishLinearAcceleration", True),
                ("Publisher.inputs:publishOrientation", True),
            ],
        },
    )
    relation = stage.GetPrimAtPath(f"{IMU_GRAPH}/ReadImu").GetRelationship("inputs:imuPrim")
    relation.SetTargets([Sdf.Path(sensor_path)])


def export_localization_stage(stage: Usd.Stage) -> str:
    root_path = stage.GetRootLayer().realPath
    if not root_path:
        fail("the open stage has no filesystem path; save Prove_sim.usd first")
    input_path = Path(root_path)
    output_path = input_path.with_name(f"{input_path.stem}_localization.usda")
    if not stage.GetRootLayer().Export(os.fspath(output_path)):
        fail(f"could not export {output_path}")
    return os.fspath(output_path)


def main() -> None:
    stage = omni.usd.get_context().get_stage()
    if stage is None:
        fail("no stage is open")
    ensure_playable_timeline(stage)
    car = find_vehicle(stage)

    rigid_body = find_rigid_body(car)
    sensor_path = create_imu_sensor(stage, rigid_body)
    create_ground_truth_graph(stage, rigid_body)
    create_imu_graph(stage, sensor_path)
    output_path = export_localization_stage(stage)

    print("Localization ROS publishers were added successfully.")
    print(f"  vehicle odom: {ODOMETRY_TOPIC} from {rigid_body.GetPath()}")
    print(f"  IMU:          {IMU_TOPIC} from {sensor_path}")
    print(f"  saved copy:   {output_path}")
    print("Open the saved copy, press Play, then start the Simulated localization terminal.")


main()
