"""Bounded ASL record reader. No image decoding or deserialization of opaque debug blobs."""

import hashlib
import json
import struct
from collections import Counter
from functools import lru_cache
from pathlib import Path

from google.protobuf import descriptor_pb2, descriptor_pool, message_factory
from google.protobuf.message import DecodeError

from . import SNAPSHOT


def digest(b):
    return hashlib.sha256(b).hexdigest()


@lru_cache(maxsize=1)
def schema():
    data = Path(__file__).with_name("alpasim.desc").read_bytes()
    if digest(data) != "dfd2711e8a92848456ee19d80f678f9c8ef07b33698b55c5c2f09546e8506c3f":
        raise ValueError("unexpected bundled descriptor")
    pool = descriptor_pool.DescriptorPool()
    for f in descriptor_pb2.FileDescriptorSet.FromString(data).file:
        pool.Add(f)
    return message_factory.GetMessageClass(pool.FindMessageTypeByName("logging.LogEntry"))


def blocks(path, hasher=None):
    log = schema()
    with Path(path).open("rb") as f:
        i = 0
        while head := f.read(4):
            off = f.tell() - 4
            if len(head) != 4:
                raise ValueError(f"truncated header at {off}")
            n = struct.unpack(">I", head)[0]
            if not 0 < n <= 256 * 1024 * 1024:
                raise ValueError(f"record length {n} unsupported at {off}")
            raw = f.read(n)
            if len(raw) != n:
                raise ValueError(f"truncated record {i} at {off}")
            if hasher is not None:
                hasher.update(head)
                hasher.update(raw)
            try:
                entry = log.FromString(raw)
            except DecodeError as e:
                raise ValueError(f"protobuf decode error at record {i}") from e
            yield dict(index=i, byte_offset=off, byte_length=n + 4), entry
            i += 1


def copy_mutated(src, dst, edit):
    """For controlled tests only. The destination must not exist."""
    with Path(dst).open("xb") as out:
        for loc, entry in blocks(src):
            if edit(loc["index"], entry) is False:
                continue
            raw = entry.SerializeToString()
            out.write(struct.pack(">I", len(raw)))
            out.write(raw)


def load_config(path=None):
    if not path:
        return {"planner_delay_us": None, "cameras": {}, "strict": False, "static_review": True}
    raw = Path(path).read_bytes()
    if len(raw) > 2**22:
        raise ValueError("configuration too large")
    if Path(path).suffix.lower() in (".yaml", ".yml"):
        import yaml

        try:
            obj = yaml.safe_load(raw)
        except yaml.YAMLError as e:
            raise ValueError("invalid YAML") from e
    else:
        obj = json.loads(raw.decode("utf-8-sig"))
    if not isinstance(obj, dict):
        raise ValueError("expected a configuration object")
    cfg = obj.get("simulation_config", obj)
    if not isinstance(cfg, dict):
        raise ValueError("invalid simulation_config")

    def num(val, minimum=0):
        if val is None:
            return None
        if type(val) is not int or val < minimum:
            raise ValueError("invalid clock value in configuration")
        return val

    cameras = {}
    for c in cfg.get("cameras", []):
        if (
            not isinstance(c, dict)
            or not isinstance(c.get("logical_id"), str)
            or not c["logical_id"]
            or c["logical_id"] in cameras
        ):
            raise ValueError("camera id missing/duplicate")
        period = num(c.get("frame_interval_us"), 1)
        phase = num(c.get("phase_us"))
        if phase is not None and (not period or phase >= period):
            raise ValueError("phase_us must be in [0, frame_interval_us)")
        cameras[c["logical_id"]] = {"period_us": period, "phase_us": phase}
    for k in ("strict", "static_review"):
        if k in cfg and type(cfg[k]) is not bool:
            raise ValueError("expected bool " + k)
    return dict(
        planner_delay_us=num(cfg.get("planner_delay_us")),
        cameras=cameras,
        control_timestep_us=num(cfg.get("control_timestep_us"), 1),
        strict=cfg.get("strict", False),
        static_review=cfg.get("static_review", True),
        config_sha256=digest(raw),
    )


def optional_canonical(entry):
    # Match semantic route content across independent session UUIDs / time origins.
    obj = entry.__class__()
    obj.CopyFrom(entry)
    for f in ("timestamp_us", "session_uuid", "debug_info"):
        if f in obj.DESCRIPTOR.fields_by_name:
            obj.ClearField(f)
    return digest(obj.SerializeToString(deterministic=True))


class Log:
    def __init__(self, path, config):
        self.cfg = config
        self.steps = []
        self.actors = {}
        self.notes = []
        self.first = {}
        self.counts = Counter()
        h = hashlib.sha256()
        self.meta = None
        scene_id = ""
        session = ""
        pending = None
        history = {}
        last_ego = None
        context = {}
        changes = {}
        cams = {}
        for loc, e in blocks(path, h):
            name = e.WhichOneof("log_entry")
            self.counts[name or "unknown"] += 1
            if name is None:
                continue
            v = getattr(e, name)
            if name == "rollout_metadata":
                if self.meta is not None or loc["index"] != 0:
                    raise ValueError("expected one ASL session, metadata first")
                self.meta = v
                sm = v.session_metadata
                session = sm.session_uuid
                self.start = sm.start_timestamp_us
                self.period = sm.control_timestep_us or config.get("control_timestep_us")
                continue
            if self.meta is None:
                raise ValueError("missing rollout_metadata")
            sid = getattr(v, "session_uuid", "")
            if session and sid and session != sid:
                raise ValueError("mixed session IDs")
            if name == "driver_session_request":
                scene_id = v.debug_info.scene_id
                self.seed = v.random_seed
            if name == "driver_ego_trajectory":
                for p in v.trajectory.poses:
                    if p.HasField("pose"):
                        history[p.timestamp_us] = (p.pose, loc)
                        if last_ego is None or p.timestamp_us >= last_ego:
                            last_ego = p.timestamp_us
            if name == "actor_poses":
                a = [p for p in v.actor_poses if p.actor_id == "EGO"]
                if len(a) == 1 and a[0].HasField("actor_pose"):
                    self.actors[v.timestamp_us] = (
                        (a[0].actor_pose, loc)
                        if v.timestamp_us not in self.actors
                        else (None, loc)
                    )
            if name == "driver_camera_image":
                z = v.camera_image
                key = z.logical_id
                if not key:
                    self.notes.append("unnamed camera at record " + str(loc["index"]))
                    continue
                ref = z.HasField("image_reference")
                stamp = z.frame_end_us
                data = dict(
                    start_us=z.frame_start_us,
                    end_us=stamp,
                    record=loc,
                    storage="bytes" if z.image_bytes else "reference" if ref else "none",
                    sha256=digest(z.image_bytes) if z.image_bytes else None,
                )
                self.first.setdefault(key, stamp)
                if key in cams and stamp <= cams[key]["end_us"]:
                    changes[key] = (
                        "duplicate_timestamp" if stamp == cams[key]["end_us"] else "out_of_order"
                    )
                if key not in cams or stamp >= cams[key]["end_us"]:
                    cams[key] = data
            if name in ("route_request", "navigation_instruction", "vectorized_observation"):
                obj = v.route if name == "route_request" else v
                context[name] = {
                    "record": loc,
                    "sha256": optional_canonical(obj),
                    "stamp_us": getattr(obj, "timestamp_us", None),
                }
            if name == "driver_request":
                t = v.time_now_us
                if t >= 2**63 or v.time_query_us >= 2**63:
                    raise ValueError("timestamp outside the supported range")
                if self.steps and t <= self.steps[-1]["t"]:
                    raise ValueError("ambiguous or reversed driver decision timestamps")
                pending = {
                    "t": t,
                    "end": v.time_query_us,
                    "idx": len(self.steps) + 1,
                    "obs": dict(cams),
                    "order": changes,
                    "context": dict(context),
                    "ego_t": last_ego,
                    "ego": history.get(last_ego, (None, None))[0],
                    "records": {"driver_request": loc},
                    "issues": [],
                    "d": None,
                    "c": None,
                    "out": None,
                }
                if last_ego is not None:
                    pending["records"]["ego"] = history[last_ego][1]
                self.steps.append(pending)
                changes = {}
            if name in ("driver_return", "controller_request", "controller_return"):
                if pending is None:
                    self.notes.append("unpaired " + name)
                    continue
                field = {
                    "driver_return": "d",
                    "controller_request": "c",
                    "controller_return": "out",
                }[name]
                if name in pending["records"]:
                    pending[field] = None
                    pending["issues"].append("multiple " + name)
                    continue
                pending["records"][name] = loc
                if field == "d":
                    if "controller_request" in pending["records"]:
                        pending["issues"].append("late Driver return")
                        continue
                    if v.HasField("debug_info"):
                        v.debug_info.ClearField("unstructured_debug_info")
                if field == "c" and (
                    v.state.timestamp_us != pending["t"] or v.future_time_us != pending["end"]
                ):
                    pending["issues"].append("unmatched controller interval")
                    continue
                pending[field] = v
        if self.meta is None or not self.steps:
            raise ValueError("unsupported ASL: missing metadata or decisions")
        if not sm.HasField("scene") and not sm.nre_uuid and not scene_id:
            self.notes.append("Missing scene identifier")
        if not self.meta.version_ids.runtime_version.version_id:
            self.notes.append("Runtime version missing")
        if self.counts["unknown"]:
            self.notes.append("Unknown LogEntry variants skipped")
        if sm.n_sim_steps and sm.n_sim_steps != len(self.steps):
            self.notes.append("declared vs observed decision count differs (check termination)")
        if (
            config.get("control_timestep_us")
            and sm.control_timestep_us
            and config["control_timestep_us"] != sm.control_timestep_us
        ):
            raise ValueError("control_timestep_us conflicts with ASL")
        self.sha = h.hexdigest()
        self.clip = sm.scene.source.clip.clip_id or scene_id
        self.asset = sm.scene.source.clip.usdz_uuid or sm.nre_uuid
        self.camera_ids = sorted(set(self.first) | set(config["cameras"]))
        self.info = dict(
            file=Path(path).name,
            sha256=self.sha,
            clip=self.clip,
            asset=self.asset,
            start_us=self.start,
            render_start_us=sm.render_start_timestamp_us or None,
            control_us=self.period,
            declared=sm.n_sim_steps,
            force_gt_us=self.meta.force_gt_duration,
            decisions=len(self.steps),
            runtime_version=self.meta.version_ids.runtime_version.version_id or None,
            driver_version=self.meta.version_ids.egodriver_version.version_id or None,
            seed=getattr(self, "seed", None),
            descriptor_commit=SNAPSHOT,
            counts=dict(self.counts),
            camera_ids=self.camera_ids,
            config=config,
            notes=self.notes,
        )
        self.gt = self.meta.ego_rig_recorded_ground_truth_trajectory
