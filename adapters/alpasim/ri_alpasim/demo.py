"""Small synthetic protobuf fixtures and controlled variants of a supplied trajectory log."""

import json
import math
import struct
from pathlib import Path

from .geometry import Path3, pose
from .io import Log, copy_mutated, schema

DEMO_CFG = {
    "planner_delay_us": 0,
    "control_timestep_us": 100000,
    "cameras": [{"logical_id": "front", "frame_interval_us": 100000, "phase_us": 0}],
}


def fill(p, x, y=0, yaw=0):
    p.vec.x = x
    p.vec.y = y
    p.quat.w = math.cos(yaw / 2)
    p.quat.z = math.sin(yaw / 2)


def addpath(p, t, x, y=0):
    v = p.poses.add()
    v.timestamp_us = t
    fill(v.pose, x, y)


def synthetic(
    dst, n=40, start=10_000_000, delay=0, scene="synthetic-road-A", version="synthetic-v1"
):
    log = schema()
    dt = 100000
    with Path(dst).open("xb") as out:

        def save(e):
            b = e.SerializeToString()
            out.write(struct.pack(">I", len(b)))
            out.write(b)

        m = log()
        z = m.rollout_metadata
        z.session_metadata.start_timestamp_us = start
        z.session_metadata.control_timestep_us = dt
        z.session_metadata.nre_uuid = scene
        z.session_metadata.n_sim_steps = n
        z.version_ids.runtime_version.version_id = version
        fill(z.transform_ego_coords_rig_to_aabb, 1.4)
        save(m)
        for i in range(n):
            now = start + i * dt
            e = log()
            im = e.driver_camera_image.camera_image
            im.logical_id = "front"
            im.frame_end_us = now
            im.frame_start_us = now - 30000
            im.image_bytes = f"synthetic-token-{i}".encode()
            save(e)
            e = log()
            addpath(e.driver_ego_trajectory.trajectory, now, i)
            save(e)
            e = log()
            e.driver_request.time_now_us = now
            e.driver_request.time_query_us = now + dt
            save(e)
            e = log()
            b = e.driver_return
            for j in range(3):
                path = b.debug_info.sampled_trajectories.add()
                for k in range(13):
                    addpath(path, now + k * dt, i + k, [0, 1, -1][j] * (k / 12) ** 2)
            b.trajectory.CopyFrom(b.debug_info.sampled_trajectories[0])
            save(e)
            h = max(0, i - math.ceil(delay / dt))
            e = log()
            c = e.controller_request
            c.state.timestamp_us = now
            c.future_time_us = now + dt
            fill(c.state.pose, i)
            c.state.state.linear_velocity.x = 10
            for k in range(13):
                addpath(c.planned_trajectory_in_rig, start + (h + k) * dt, k)
            save(e)
            e = log()
            ret = e.controller_return
            if i % 2:
                p = ret.states.add()
                p.timestamp_us = now + dt
                fill(p.pose_local_to_rig, i + 1)
            else:
                ret.pose_local_to_rig.timestamp_us = now + dt
                fill(ret.pose_local_to_rig.pose, i + 1)
            save(e)
            e = log()
            e.actor_poses.timestamp_us = now + dt
            a = e.actor_poses.actor_poses.add()
            a.actor_id = "EGO"
            fill(a.actor_pose, i + 2.4)
            save(e)


def alternative(src, dst, decision, candidate):
    """Change one return and its reference together. Feedback is deliberately untouched."""
    g = Log(src, {"cameras": {}})
    s = g.steps[decision - 1]
    p = s["d"].debug_info.sampled_trajectories[candidate]
    curve = Path3.read(p).rel(pose(s["ego"]))

    def edit(i, e):
        if i == s["records"]["driver_return"]["index"]:
            e.driver_return.trajectory.CopyFrom(p)
        if i == s["records"]["controller_request"]["index"]:
            ref = e.controller_request.planned_trajectory_in_rig
            ref.CopyFrom(p)
            for a, x, q in zip(ref.poses, curve.xyz, curve.r.as_quat()):
                a.pose.vec.x, a.pose.vec.y, a.pose.vec.z = x
                a.pose.quat.x, a.pose.quat.y, a.pose.quat.z, a.pose.quat.w = q

    copy_mutated(src, dst, edit)


def demo(folder):
    folder.mkdir(exist_ok=True, parents=True)
    if any(folder.iterdir()):
        raise ValueError("demo requires an empty destination")
    a = folder / "A.asl"
    b = folder / "B.asl"
    synthetic(a)
    alternative(a, b, 17, 1)
    cfg = folder / "schedule.json"
    cfg.write_text(json.dumps(DEMO_CFG, indent=2), encoding="utf-8")
    return a, b, cfg
