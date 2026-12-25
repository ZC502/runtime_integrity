"""Noise envelopes from nominal repetitions, never from the run under test."""

import json
from pathlib import Path

import numpy as np

from . import SCHEMA
from .audit import DEFAULTS, FAIL, audit
from .diff import compare
from .io import digest


def profile(log):
    return {
        "camera_ids": log.camera_ids,
        "period_us": log.period,
        "planner_delay_us": log.cfg["planner_delay_us"],
        "cameras": log.cfg["cameras"],
    }


def envelope(numbers, floor):
    return max(floor, 1.25 * float(np.percentile(numbers, 99.5))) if numbers else None


def calibrate(logs):
    if len(logs) < 2 or len({x.sha for x in logs}) != len(logs):
        raise ValueError("need at least two distinct baseline logs, not copies")
    if any(profile(x) != profile(logs[0]) for x in logs):
        raise ValueError("calibration requires the same sensing and control profile")
    for field in ("runtime_version", "driver_version", "force_gt_us"):
        if len({g.info[field] for g in logs}) > 1:
            raise ValueError("calibration baseline differs in " + field)
    reports = [audit(g, DEFAULTS) for g in logs]
    if any(r["status"] == FAIL for r in reports):
        raise ValueError("baseline violates an explicit contract")
    metrics = []
    tracking = []
    slopes = []
    warnings = []
    for a in reports:
        for s in a["rows"]:
            e = s["checks"]["transform"]
            if "pos_mm" in e:
                metrics.append(e)
            t = s["checks"]["tracking"].get("pos_mm")
            if t is not None:
                tracking.append(t)
        for r in a["trends"].values():
            if "slope_ms_s" in r:
                slopes.append(abs(r["slope_ms_s"]))
    diffmetrics = []
    for b in logs[1:]:
        result = compare(logs[0], b, DEFAULTS)
        if not result["comparable"] or result["unpaired"]:
            raise ValueError("calibrate on complete, aligned repeats of the same scene")
        if result["changed_steps"]:
            warnings.append("baseline has differences, inspect before using thresholds")
        for s in result["rows"]:
            diffmetrics += list(s["metrics"].values())
    if not metrics or not diffmetrics:
        raise ValueError("insufficient measured baseline trajectories")
    lim = DEFAULTS.copy()
    for key in ("pos_mm", "angle_deg"):
        lim[key] = envelope([r[key] for r in metrics], DEFAULTS[key])
        lim["diff_" + key] = envelope([r[key] for r in diffmetrics], DEFAULTS[key])
    lim["tracking_mm"] = envelope(tracking, 1.0)
    lim["slope_ms_s"] = envelope(slopes, 0.001) if len(slopes) >= 2 else None
    if len(logs) < 3:
        warnings.append("exploratory only, fewer than three distinct rollouts")
    if not slopes:
        warnings.append("insufficient duration for slope calibration")
    return dict(
        schema=SCHEMA,
        mode="calibration",
        profile=profile(logs[0]),
        limits=lim,
        source_sha256=[x.sha for x in logs],
        sample_counts=dict(
            reference=len(metrics),
            pair=len(diffmetrics),
            tracking=len(tracking),
            trend=len(slopes),
        ),
        notes=warnings
        + [
            "Operator must confirm normal runs and matching configurations. A different hash does not prove independent acquisition."
        ],
    )


def load_limits(path, logs):
    if path is None:
        return DEFAULTS.copy(), None
    raw = Path(path).read_bytes()
    cal = json.loads(raw)
    if cal["schema"] != SCHEMA or cal["mode"] != "calibration":
        raise ValueError("wrong calibration schema")
    if any(profile(g) != cal["profile"] for g in logs):
        raise ValueError("calibration profile mismatch")
    if any(g.sha in cal["source_sha256"] for g in logs):
        raise ValueError("calibration leak: input was a calibration trace")
    limits = cal["limits"]
    if set(limits) != set(DEFAULTS) | {"diff_pos_mm", "diff_angle_deg"}:
        raise ValueError("incomplete calibration limits")
    for k, v in limits.items():
        if v is None and DEFAULTS.get(k) is None and k in DEFAULTS:
            continue
        if (
            type(v) not in (float, int)
            or not np.isfinite(v)
            or (v <= 0 and not (k == "clock_us" and v == 0))
        ):
            raise ValueError("invalid limit " + k)
    return limits, {"sha256": digest(raw), "notes": cal["notes"]}


def diff_limits(limits):
    return {**limits, **{k: limits.get("diff_" + k, limits[k]) for k in ("pos_mm", "angle_deg")}}
