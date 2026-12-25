"""Two ASL traces, aligned by integer simulator time. Never pair by the row ordinal."""

from collections import Counter

from .audit import PASS, REVIEW, U, act_changed, act_error
from .geometry import assign, cost, pose_diff


def compare_step(a, b, limits):
    delta = b["t"] - a["t"]
    changes = []
    unknown = []
    metrics = {}
    coverage = []

    def change(stage, **details):
        changes.append(dict(stage=stage, **details))

    def compare(stage, e):
        if e is None:
            unknown.append(stage)
            return
        coverage.append(stage)
        if "pos_mm" in e:
            metrics[stage] = e
        if cost(e, limits) > 1:
            change(stage, **e)

    def poses(stage, key):
        x, y = a[key], b[key]
        compare(stage, pose_diff(x, y) if x is not None and y is not None else None)

    def traj(stage, key):
        x, y = a[key], b[key]
        compare(stage, x.diff(y, delta) if x is not None and y is not None else None)

    def control(stage, key):
        x, y = a[key], b[key]
        if not x or not y:
            unknown.append(stage)
            return
        coverage.append(stage)
        e = act_error(x, y, delta)
        if act_changed(e, limits):
            change(stage, **e)

    if b["end"] - a["end"] != delta:
        change("decision_horizon", delta_us=b["end"] - a["end"] - delta)
    for cid in sorted(set(a["obs"]) | set(b["obs"])):
        x, y = a["obs"].get(cid), b["obs"].get(cid)
        if not x or not y:
            unknown.append("camera/" + cid)
            continue
        coverage.append("frame_time/" + cid)
        ages = [a["t"] - x["end_us"], b["t"] - y["end_us"]]
        if abs(ages[1] - ages[0]) > limits["clock_us"]:
            change("camera_time", camera=cid, age_us=ages, delta_us=ages[1] - ages[0])
        if not x["sha256"] or not y["sha256"]:
            unknown.append("camera_bytes/" + cid)
        elif x["end_us"] + delta == y["end_us"]:
            coverage.append("camera_bytes/" + cid)
            if x["sha256"] != y["sha256"]:
                change("camera_bytes", camera=cid, sha256=[x["sha256"], y["sha256"]])
        else:
            unknown.append("camera_bytes/" + cid)
    if a["ego_t"] is not None and b["ego_t"] is not None and a["ego_t"] + delta != b["ego_t"]:
        change("ego_time", delta_us=b["ego_t"] - a["ego_t"] - delta)
    poses("ego_estimate", "base")
    for k in sorted(set(a["context"]) | set(b["context"])):
        x, y = a["context"].get(k), b["context"].get(k)
        if not x or not y:
            unknown.append(k)
            continue
        coverage.append(k)
        if k == "vectorized_observation" and delta:
            # Nested actor time arrays carry absolute timestamps, so a raw digest would mislead.
            unknown.append("vectorized_payload_with_shift")
            coverage.remove(k)
        elif x["sha256"] != y["sha256"]:
            change(k, reason="payload_digest")
        if x["stamp_us"] and y["stamp_us"] and x["stamp_us"] + delta != y["stamp_us"]:
            change(k, reason="context_time")
    bag = assign(a["sample_rig"], b["sample_rig"], limits, delta)
    if bag is None:
        unknown.append("candidate_set")
    else:
        coverage.append("candidate_set")
        if not bag["same"]:
            change("candidate_set", **bag)
        if "max_pair" in bag and "pos_mm" in bag["max_pair"]:
            metrics["candidate_set"] = bag["max_pair"]
    if a["row"]["terminal"] != b["row"]["terminal"] and a["d"] and b["d"]:
        change("driver_termination")
    for key, kind, path, act in [
        ("driver", "driver_kind", "in_rig", "driver_act"),
        ("controller", "ctrl_kind", "ref", "ctrl_act"),
    ]:
        if key == "controller":
            poses("controller_state", "state")
        if a[kind] is None or b[kind] is None:
            unknown.append(key + "_command")
            continue
        if a[kind] != b[kind]:
            change(key + "_mode", modes=[a[kind], b[kind]])
            continue
        if a[kind] == "actuation_commands":
            control(key + "_actuation", act)
            continue
        if key == "driver":
            n = [s["row"]["driver_points"] for s in (a, b)]
            if 0 in n:
                if n[0] != n[1]:
                    change("driver_availability", points=n)
                coverage.append("driver_availability")
                continue
        stage = key + "_output" if key == "driver" else "controller_reference"
        before = len(changes)
        traj(stage, path)
        if key == "driver" and len(changes) > before:
            old, new = a["candidate"]["matches"], b["candidate"]["matches"]
            if (
                bag
                and bag["same"]
                and old
                and new
                and len(old) == len(new) == 1
                and bag["map_a_to_b"][old[0]] != new[0]
            ):
                changes[-1].update(
                    subtype="same_set_different_return", match_a=old[0], match_b=new[0]
                )
        if key == "controller" and a["c"].coerce_dynamic_state != b["c"].coerce_dynamic_state:
            change("controller_coercion")
    poses("controller_feedback", "executed")
    poses("ego_actor_rig", "ground")
    substantive = bool(set(coverage) - {"driver_availability"})
    return dict(
        status=REVIEW if changes else PASS if substantive else U,
        changes=changes,
        unobservable=unknown,
        compared=coverage,
        metrics=metrics,
        candidate_assignment=bag,
    )


def compare(a, b, limits, offset=0, assume=False):
    # Offset is subtracted from B elapsed time. No fitted lag or nearest-neighbour time warp.
    why = None
    if (a.clip and b.clip and a.clip != b.clip) or (a.asset and b.asset and a.asset != b.asset):
        why = "different_scene"
    elif not ((a.clip and a.clip == b.clip) or (a.asset and a.asset == b.asset) or assume):
        why = "missing_scene_identity"
    if a.period and b.period and a.period != b.period:
        why = why or "different_control_cadence"
    aa = {s["t"] - a.start: s for s in a.steps}
    bb = {s["t"] - b.start - offset: s for s in b.steps}
    overlap = len(aa.keys() & bb.keys())
    if not overlap:
        why = why or "no_shared_decision_times"
    base = dict(
        status=U,
        comparable=False,
        reason=why,
        aligned_count=overlap,
        elapsed_offset_b_us=offset,
        assume_same_scene=assume,
        first=None,
        rows=[],
        coverage={},
        config_changes=[
            k for k in ("planner_delay_us", "cameras") if a.cfg.get(k) != b.cfg.get(k)
        ],
        metadata_changes=[
            k
            for k in (
                "seed",
                "driver_version",
                "runtime_version",
                "force_gt_us",
                "render_start_us",
            )
            if a.info.get(k) != b.info.get(k)
        ],
    )
    if why:
        return base
    rows = []
    first = None
    counts = Counter()
    unavail = Counter()
    for t in sorted(set(aa) | set(bb)):
        x = aa.get(t)
        y = bb.get(t)
        if x and y:
            m = compare_step(x, y, limits)
        else:
            m = dict(
                status=REVIEW,
                changes=[dict(stage="decision_coverage", missing="A" if not x else "B")],
                metrics={},
                unobservable=["unpaired_step"],
                compared=[],
                candidate_assignment=None,
            )
        m.update(elapsed_us=t, a=x["idx"] if x else None, b=y["idx"] if y else None)
        counts.update(m["compared"])
        unavail.update(m["unobservable"])
        if m["changes"] and first is None:
            first = dict(
                index=len(rows),
                elapsed_us=t,
                a=m["a"],
                b=m["b"],
                stage=m["changes"][0]["stage"],
                changes=m["changes"],
            )
        rows.append(m)
    sufficient = any(k != "driver_availability" for k in counts)
    st = REVIEW if first else PASS if sufficient else U
    base.update(
        status=st,
        comparable=sufficient,
        reason=None if sufficient else "no_common_measured_fields",
        first=first if sufficient else None,
        rows=rows,
        coverage=dict(counts),
        unavailable_counts=dict(unavail),
        changed_steps=sum(bool(r["changes"]) for r in rows),
        unpaired=sum(not r["a"] or not r["b"] for r in rows),
    )
    return base
