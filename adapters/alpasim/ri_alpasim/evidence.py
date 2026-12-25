"""Minimal locally reproducible evidence. No raw sensor payloads or opaque blobs."""

from . import SCHEMA
from .audit import FAIL, REVIEW


def matrix(m):
    return m.tolist() if m is not None else None


def snap(path):
    return path.snapshot() if path is not None else None


def packet(g, s, full):
    r = s["row"]
    src = r["checks"]["transform"].get("source_us")
    source = g.by_t.get(src)
    mats = {
        name: matrix(s[key])
        for key, name in [
            ("base", "driver_estimated_rig_in_local"),
            ("state", "controller_rig_in_local"),
            ("used_base", "reference_base_in_local"),
            ("executed", "controller_end_rig_in_local"),
            ("ground", "actor_end_rig_in_local"),
        ]
    }
    out = dict(
        decision=s["idx"],
        time_us=s["t"],
        target_us=s["end"],
        records=r["records"],
        camera=r["camera"],
        context=r["context"],
        checks=r["checks"],
        matrices=mats,
        source_records=source["records"] if source else None,
        driver_request={"time_now_us": s["t"], "time_query_us": s["end"]},
        driver_return={
            "type": s["driver_kind"],
            "points": r["driver_points"],
            "terminal": r["terminal"],
        },
        controller_request={
            "type": s["ctrl_kind"],
            "points": r["controller_points"],
            "coerce_dynamic_state": bool(s["c"].coerce_dynamic_state) if s["c"] else None,
        },
    )
    if full:
        out["driver_return"].update(
            local=snap(s["plan"]),
            actuation=s["driver_act"],
            sampled_local=[snap(p) for p in s["sampled"]],
        )
        out["controller_request"].update(reference_rig=snap(s["ref"]), actuation=s["ctrl_act"])
    return out


def evidence(report, logs, k):
    e = {
        "schema": SCHEMA,
        "mode": report["mode"],
        "radius": k,
        "windows": [],
        "indexing": "decision is 1-based, record index and waypoint are 0-based, byte offsets include the length header",
        "scope": "Derived excerpts and ASL pointers. Not a self-contained simulator replay.",
        "sources": {n: {"file": v.info["file"], "sha256": v.sha} for n, v in zip("AB", logs)},
    }
    if report["mode"] == "diff":
        first = report["diff"]["first"]
        idx = first["index"] if first else None
        rows = report["diff"]["rows"]
    else:
        rows = report["audits"]["A"]["rows"]
        idx = next((i for i, z in enumerate(rows) if z["status"] in (FAIL, REVIEW)), None)
    if idx is None:
        return e
    for i in range(max(0, idx - k), min(len(rows), idx + k + 1)):
        r = rows[i]
        window = {
            "elapsed_us": r["elapsed_us"],
            "focus": i == idx,
            "changes": r.get("changes", []),
        }
        for code, log in zip("AB", logs):
            n = r.get(code.lower(), r.get("decision"))
            window[code] = packet(log, log.steps[n - 1], True) if n else None
        e["windows"].append(window)
    return e
