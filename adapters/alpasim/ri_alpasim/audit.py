"""Single-log checks. The recorded boundary never proves a model actually used a frame."""

import math
from bisect import bisect_right
from collections import Counter

import numpy as np
from scipy.stats import theilslopes

from .geometry import Path3, candidate_info, cost, invert, pose, pose_diff

PASS = "PASS"
REVIEW = "REVIEW"
FAIL = "FAIL"
U = "UNOBSERVABLE"
DEFAULTS = {
    "pos_mm": 1.0,
    "angle_deg": 0.01,
    "clock_us": 0,
    "tracking_mm": None,
    "slope_ms_s": None,
    "min_span_s": 30,
    "min_steps": 50,
    "actuation_abs": 1e-6,
}
HIDDEN = [
    "model_consumed_frames",
    "model_internal_selection",
    "actual_buffer_id",
    "cosmos_commit_version",
    "network_latency",
]


def status(values):
    v = set(values)
    return next((x for x in (FAIL, REVIEW, PASS) if x in v), U)


def check(st, note, **kw):
    return {"status": st, "reason": note, **kw}


def act_samples(msg):
    if msg is None or msg.WhichOneof("command") != "actuation_commands":
        return None
    a = [
        [p.timestamp_us, p.acceleration_mps2, p.front_steering_angle_rad]
        for p in msg.actuation_commands.commands
    ]
    if not a or any(not math.isfinite(y) for x in a for y in x):
        return None
    return a


def covers(a, t, end):
    return (
        len(a) >= 2
        and all(i[0] < j[0] for i, j in zip(a, a[1:]))
        and a[0][0] <= t < end <= a[-1][0]
    )


def act_error(a, b, shift=0):
    if len(a) != len(b) or any(q[0] - p[0] != shift for p, q in zip(a, b)):
        return {"grid": "actuation"}
    return dict(
        max_accel_mps2=max(abs(q[1] - p[1]) for p, q in zip(a, b)),
        max_steer_rad=max(abs(q[2] - p[2]) for p, q in zip(a, b)),
    )


def act_changed(e, limits):
    return "grid" in e or max(e.values()) > limits["actuation_abs"]


def reference_base(log, step):
    if step["ego_t"] != step["t"]:
        return None
    return pose(step["ego"])


def prepare(log, limits):
    log.gt_curve = Path3.read(log.gt)
    log.by_t = {s["t"]: s for s in log.steps}
    log.ts = list(log.by_t)
    tr = pose(log.meta.transform_ego_coords_rig_to_aabb)
    for s in log.steps:
        d, c, out = s["d"], s["c"], s["out"]
        s["t"]
        s["base"] = reference_base(log, s)
        s["state"] = pose(c.state.pose) if c else None
        s["plan"] = Path3.read(d.trajectory) if d else None
        s["ref"] = Path3.read(c.planned_trajectory_in_rig) if c else None
        s["driver_act"] = act_samples(d)
        s["ctrl_act"] = act_samples(c)
        s["sampled"] = [Path3.read(x) for x in d.debug_info.sampled_trajectories] if d else []
        s["candidate"] = candidate_info(s["sampled"], s["plan"], limits)
        s["driver_kind"] = d.WhichOneof("command") if d else None
        s["ctrl_kind"] = c.WhichOneof("command") if c else None
        s["executed"] = None
        if out:
            last = out.states[-1] if out.states else out.pose_local_to_rig
            if last.timestamp_us == s["end"]:
                s["executed"] = pose(last.pose_local_to_rig if out.states else last.pose)
            else:
                s["issues"].append("unmatched controller response timestamp")
        actor, loc = log.actors.get(s["end"], (None, None))
        if loc:
            s["records"]["actor_at_target"] = loc
        ego = pose(actor)
        s["ground"] = ego @ invert(tr) if ego is not None and tr is not None else None
        # AABB is a separate reference point. Never compare the unconverted actor center directly.
        s["in_rig"] = (
            s["plan"].rel(s["base"]) if s["plan"] is not None and s["base"] is not None else None
        )
        s["sample_rig"] = [
            p.rel(s["base"]) if p is not None and s["base"] is not None else None
            for p in s["sampled"]
        ]


def cameras(log, s, prev, limits):
    result = {}
    t = s["t"]
    for cid in log.camera_ids:
        im = s["obs"].get(cid)
        cfg = log.cfg["cameras"].get(cid, {})
        period = cfg.get("period_us")
        phase = cfg.get("phase_us")
        if not im:
            result[cid] = {
                "freshness": check(U, "no_logged_frame"),
                "repeat": check(U, "no_logged_frame"),
            }
            continue
        explicit = phase is not None
        expected = None
        extra = None
        age = t - im["end_us"]
        if period:
            epoch = log.start + phase if explicit else log.first[cid]
            expected = t - (t - epoch) % period
            extra = expected - im["end_us"]
        field = dict(
            age_us=age,
            expected_us=expected,
            extra_age_us=extra,
            phase_origin="explicit" if explicit else "first_logged" if period else "unknown",
        )
        if cid in s["order"]:
            fresh = check(REVIEW, s["order"][cid], **field)
        elif age < 0 or im["start_us"] > im["end_us"]:
            fresh = check(REVIEW, "future_or_invalid_exposure", **field)
        elif extra is None:
            fresh = check(U, "schedule_missing", **field)
        elif abs(extra) > limits["clock_us"]:
            fresh = check(REVIEW, "logged_frame_off_schedule", **field)
        else:
            fresh = check(PASS, "on_schedule_logged", **field)
        last = prev.get(cid)
        if not im["sha256"] or not last or not last["sha256"]:
            repeat = check(U, "two_inline_images_required")
        elif last["end_us"] == im["end_us"]:
            repeat = check(U, "no_new_sample")
        elif last["sha256"] != im["sha256"]:
            repeat = check(PASS, "bytes_changed")
        elif (
            not log.cfg["static_review"]
            and s["c"]
            and s["c"].state.state.HasField("linear_velocity")
            and np.linalg.norm([getattr(s["c"].state.state.linear_velocity, v) for v in "xyz"])
            < 0.1
        ):
            repeat = check(U, "static_repeat_review_suppressed")
        else:
            repeat = check(REVIEW, "same_encoded_bytes")
        result[cid] = {"freshness": fresh, "repeat": repeat, **im}
    return result


def source_checks(log, s, limits):
    # Compare the visible reference timestamp with the configured selection rule.
    # Identity of a buffered object is not part of the wire format.
    t = s["t"]
    c = s["c"]
    ref = s["ref"]
    delay = log.cfg["planner_delay_us"]
    unknown = check(U, "no_comparable_reference")
    if c is None:
        return unknown, unknown, None
    sel = check(U, "planner_delay_not_declared")
    anchor = None
    if delay is not None:
        idx = max(0, bisect_right(log.ts, t - delay) - 1)
        anchor = log.ts[idx]
        if log.period and (t - log.ts[0]) // log.period != s["idx"] - 1:
            anchor = None
    if s["ctrl_kind"] == "actuation_commands":
        actual = s["ctrl_act"]
        proposed = log.by_t[anchor]["driver_act"] if anchor is not None else None
        if actual and not covers(actual, t, s["end"]):
            return check(FAIL, "actuation_interval_not_covered"), unknown, None
        if not actual or not proposed:
            return check(U, "actuation_source_not_identifiable"), unknown, None
        e = act_error(proposed, actual)
        return (
            check(
                REVIEW if act_changed(e, limits) else PASS,
                "scheduled_actuation_comparison",
                expected_us=anchor,
                **e,
            ),
            check(U, "actuation_not_a_pose"),
            None,
        )
    if ref is None:
        return sel, unknown, None
    first = int(ref.ts[0])
    candidate = log.by_t.get(first)
    if anchor is not None:
        sel = check(
            PASS if first == anchor else REVIEW,
            "reference_time_vs_expected",
            expected_us=anchor,
            observed_us=first,
            lag_us=anchor - first,
        )
    if not candidate:
        return sel, check(U, "reference_start_has_no_decision"), None
    if candidate["issues"] or s["issues"]:
        return check(U, "ambiguous_exchange"), check(U, "ambiguous_exchange"), None
    command = candidate["in_rig"]
    gt_end = (log.info["render_start_us"] or log.start) + log.meta.force_gt_duration
    possible_gt = (
        candidate["c"] is not None
        and candidate["c"].coerce_dynamic_state
        and first <= gt_end
        and log.meta.force_gt_duration > 0
    )
    can_compare = command is not None and np.array_equal(command.ts, ref.ts)
    options = []
    if can_compare:
        options.append(("driver_estimated_rig", command, candidate["base"]))
    if possible_gt and log.gt_curve is not None and candidate["state"] is not None:
        gt = log.gt_curve.at(ref.ts)
        if gt is not None:
            options.append(("recorded_gt_rig", gt.rel(candidate["state"]), candidate["state"]))
    if not options:
        return sel, check(U, "missing_anchor_or_different_grid"), None
    # When the handoff is unclear, compare both and explicitly record competing hypotheses.
    errors = [p.diff(ref) for _, p, _ in options]
    best = min(range(len(errors)), key=lambda i: cost(errors[i], limits))
    name, _, base = options[best]
    e = errors[best]
    mismatch = cost(e, limits) > 1
    decisive = (
        log.cfg["strict"]
        and not possible_gt
        and anchor == first
        and candidate["plan"] is not None
        and not candidate["issues"]
        and not s["issues"]
    )
    st = (FAIL if decisive else REVIEW) if mismatch else PASS
    if possible_gt and not any(opt[0] == "recorded_gt_rig" for opt in options) and mismatch:
        st = U
    return (
        sel,
        check(
            st,
            "transform_exceeds_limit" if mismatch else "reference_reconstructed",
            source_hypothesis=name,
            source_us=first,
            hypotheses=[opt[0] for opt in options],
            count=len(ref.ts),
            **e,
        ),
        base,
    )


def track(log, s, limits):
    ref = s["ref"]
    actual = s["executed"]
    if ref is None or actual is None:
        return check(U, "missing_plan_or_feedback")
    origin = log.by_t.get(int(ref.ts[0]), {}).get("state")
    target = ref.at([s["end"]])
    if origin is None or target is None:
        return check(U, "tracking_target_not_covered")
    e = pose_diff(origin @ target.matrix(), actual)
    if limits["tracking_mm"] is None:
        return check(U, "measured_no_tracking_baseline", **e)
    return check(
        REVIEW if e["pos_mm"] > limits["tracking_mm"] else PASS, "tracking_before_ground", **e
    )


def trend(log, rows, limits):
    out = {}
    for cid in log.camera_ids:
        pairs = [(r["time_us"], r["camera"][cid]["freshness"].get("extra_age_us")) for r in rows]
        pairs = [(x, y) for x, y in pairs if y is not None]
        if (
            len(pairs) < limits["min_steps"]
            or (pairs[-1][0] - pairs[0][0]) < limits["min_span_s"] * 1e6
        ):
            out[cid] = check(U, "insufficient_span_or_samples", samples=len(pairs))
            continue
        a = np.asarray(pairs)[np.linspace(0, len(pairs) - 1, min(len(pairs), 512), dtype=int)]
        slope = float(theilslopes(a[:, 1] / 1e3, (a[:, 0] - a[0, 0]) / 1e6).slope)
        st = (
            U
            if limits["slope_ms_s"] is None
            else REVIEW
            if abs(slope) > limits["slope_ms_s"]
            else PASS
        )
        out[cid] = check(
            st,
            "theil_sen_logged_extra_age" if st != U else "measured_no_slope_baseline",
            slope_ms_s=slope,
            samples=len(pairs),
            fit_points=len(a),
        )
    return out


def audit(log, limits):
    prepare(log, limits)
    rows = []
    prev = {}
    for i, s in enumerate(log.steps):
        t = s["t"]
        cs = cameras(log, s, prev, limits)
        prev = s["obs"]
        sel, trans, base = source_checks(log, s, limits)
        s["used_base"] = base
        dx = t - log.steps[i - 1]["t"] if i else None
        if s["issues"]:
            align = check(U, "; ".join(s["issues"]))
        elif s["end"] <= t:
            align = check(FAIL, "invalid_request_interval")
        elif dx and log.period and dx != log.period:
            align = check(REVIEW, "decision_gap", dt_us=dx)
        else:
            align = check(PASS, "request_interval", dt_us=dx)
        ego_age = t - s["ego_t"] if s["ego_t"] is not None else None
        cand = s["candidate"]
        cc = (
            check(U, "no_comparable_samples")
            if cand["nearest"] is None
            else check(
                PASS if len(cand["matches"]) == 1 else REVIEW,
                "geometric_match" if cand["matches"] else "no_close_sample_optimizer_possible",
            )
        )
        cc.update(cand)
        checks = {
            "interval": align,
            "ego": check(
                U if s["ego"] is None else REVIEW if ego_age != 0 else PASS,
                "logged_ego_age",
                age_us=ego_age,
            ),
            "frame_time": check(
                status(c["freshness"]["status"] for c in cs.values()), "logged_only"
            ),
            "content": check(
                status(c["repeat"]["status"] for c in cs.values()), "latest_inline_pair"
            ),
            "driver_samples": cc,
            "selection_time": sel,
            "transform": trans,
            "tracking": track(log, s, limits),
        }
        if s["d"] is None:
            checks["driver_response"] = check(U, "not_recorded_or_ambiguous")
        elif s["d"].terminate_session:
            checks["driver_response"] = check(PASS, "terminal_response")
        elif s["driver_kind"] == "trajectory" and not s["d"].trajectory.poses:
            checks["driver_response"] = check(U, "empty_trajectory_may_be_priming")
        elif s["plan"] is not None or s["driver_act"]:
            checks["driver_response"] = check(PASS, "structured_output")
        else:
            checks["driver_response"] = check(U, "no_supported_command")
        if s["driver_kind"] == "actuation_commands":
            a = s["driver_act"]
            checks["driver_coverage"] = check(
                U if not a else PASS if covers(a, t, s["end"]) else FAIL, "timed_actuation"
            )
        if s["executed"] is not None and s["ground"] is not None:
            correction = pose_diff(s["executed"], s["ground"])
        else:
            correction = None
        r = dict(
            decision=s["idx"],
            time_us=t,
            elapsed_us=t - log.start,
            target_us=s["end"],
            status=status(x["status"] for x in checks.values()),
            checks=checks,
            records=s["records"],
            camera=cs,
            context=s["context"],
            driver_kind=s["driver_kind"],
            controller_kind=s["ctrl_kind"],
            driver_points=len(s["d"].trajectory.poses)
            if s["d"] and s["driver_kind"] == "trajectory"
            else None,
            controller_points=len(s["ref"].ts) if s["ref"] is not None else None,
            ground_delta=correction,
            terminal=bool(s["d"] and s["d"].terminate_session),
        )
        s["row"] = r
        rows.append(r)
    long = trend(log, rows, limits)
    overall = status([r["status"] for r in rows] + [x["status"] for x in long.values()])
    if overall == PASS and log.notes:
        overall = REVIEW
    stats = {}
    for key in sorted({k for r in rows for k in r["checks"]}):
        stats[key] = dict(Counter(r["checks"].get(key, {}).get("status", U) for r in rows))
    # A dedicated scope for drivers with an intentional empty-trajectory phase.
    emitted = [r for r in rows if r["driver_kind"] == "trajectory" and r["driver_points"]]
    if emitted:
        stats["samples_when_emitted"] = dict(
            Counter(r["checks"]["driver_samples"]["status"] for r in emitted)
        )
    for k in HIDDEN:
        stats[k] = {U: len(rows)}
    for cid in log.camera_ids:
        stats["camera_bytes/" + cid] = dict(
            Counter(PASS if r["camera"][cid].get("sha256") else U for r in rows)
        )
        for key in ("freshness", "repeat"):
            stats[key + "/" + cid] = dict(Counter(r["camera"][cid][key]["status"] for r in rows))
    if not any(
        r["checks"][key]["status"] != U
        for r in rows
        for key in (
            "driver_response",
            "frame_time",
            "transform",
            "content",
            "selection_time",
            "ego",
        )
    ):
        if overall != FAIL:
            overall = U
    return dict(
        status=overall,
        metadata=log.info,
        coverage=stats,
        trends=long,
        unobservable=HIDDEN,
        rows=rows,
    )
