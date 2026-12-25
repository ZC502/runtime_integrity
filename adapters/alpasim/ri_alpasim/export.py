"""Atomic, offline reports. No paths to original camera files are opened."""

import csv
import io
import json
import os
import tempfile
from pathlib import Path

import numpy as np


def write(path, content):
    with tempfile.NamedTemporaryFile(
        "w", encoding="utf-8", newline="", dir=path.parent, delete=False
    ) as f:
        f.write(content)
    os.replace(f.name, path)


def dumps(obj):
    return json.dumps(obj, ensure_ascii=False, allow_nan=False, separators=(",", ":"))


def save_json(path, obj):
    write(path, json.dumps(obj, ensure_ascii=False, allow_nan=False, indent=2) + "\n")


def packet_summary(report, logs):
    audits = report["audits"]
    diff = report.get("diff")
    summary = {k: v for k, v in report.items() if k not in ("audits", "diff")}
    summary["runs"] = [{k: v for k, v in obj.items() if k != "rows"} for obj in audits.values()]
    summary["first"] = diff["first"] if diff else None
    summary["pair"] = {k: v for k, v in diff.items() if k != "rows"} if diff else None
    summary["items"] = []
    steps = (
        diff["rows"]
        if diff
        else [
            dict(
                a=r["decision"],
                b=None,
                elapsed_us=r["elapsed_us"],
                status=r["status"],
                changes=[],
                metrics={},
                unobservable=[],
                compared=[],
            )
            for r in audits["A"]["rows"]
        ]
    )
    for row in steps:
        item = {
            k: row[k]
            for k in (
                "elapsed_us",
                "a",
                "b",
                "changes",
                "status",
                "metrics",
                "unobservable",
                "compared",
            )
        }
        if diff:
            item["assignment"] = row["candidate_assignment"]
        st = [log.steps[row[k] - 1] if row[k] else None for log, k in zip(logs, "ab")]
        item["detail"] = [s["row"] if s else None for s in st]
        # Plot matched Driver waypoints, never assume that the two paths were executed.
        if diff and all(s and s["in_rig"] is not None for s in st):
            a, b = [s["in_rig"] for s in st]
            if np.array_equal(a.ts - st[0]["t"], b.ts - st[1]["t"]):
                step = max(1, len(a.ts) // 120)
                dr = np.linalg.norm(a.xyz - b.xyz, axis=1) * 1e3
                ix = np.unique(np.r_[np.arange(0, len(a.ts), step), len(a.ts) - 1, dr.argmax()])
                item["curve"] = [
                    [(int(a.ts[i]) - st[0]["t"]) / 1e6, round(float(dr[i]), 5)] for i in ix
                ]
        summary["items"].append(item)
    return summary


def export(folder, report, ev, logs):
    save_json(folder / "report.json", report)
    save_json(folder / "evidence.json", ev)
    table = io.StringIO(newline="")
    out = csv.writer(table)
    out.writerow(
        [
            "side",
            "decision",
            "elapsed_us",
            "time_us",
            "request_record",
            "return_record",
            "controller_record",
            "status",
            "camera_time",
            "repeat",
            "ego_age_us",
            "driver_points",
            "candidates",
            "matched_0based",
            "reference_start_lag_us",
            "position_mm",
            "rotation_deg",
            "tracking_mm",
            "source_hypothesis",
            "model_consumed_frames",
        ]
    )
    for key, run in report["audits"].items():
        for r in run["rows"]:
            c = r["checks"]
            i = r["records"]
            s = c["driver_samples"]
            tr = c["transform"]
            out.writerow(
                [
                    key,
                    r["decision"],
                    r["elapsed_us"],
                    r["time_us"],
                    *(
                        i.get(v, {}).get("index")
                        for v in ("driver_request", "driver_return", "controller_request")
                    ),
                    r["status"],
                    c["frame_time"]["status"],
                    c["content"]["status"],
                    c["ego"].get("age_us"),
                    r["driver_points"],
                    s["count"],
                    dumps(s["matches"]),
                    c["selection_time"].get("lag_us"),
                    tr.get("pos_mm"),
                    tr.get("angle_deg"),
                    c["tracking"].get("pos_mm"),
                    tr.get("source_hypothesis"),
                    "UNOBSERVABLE",
                ]
            )
    write(folder / "decisions.csv", table.getvalue())
    if report.get("diff") is not None:
        table = io.StringIO(newline="")
        out = csv.writer(table)
        out.writerow(
            [
                "elapsed_us",
                "a_decision",
                "b_decision",
                "status",
                "stages",
                "driver_mm",
                "controller_mm",
                "feedback_mm",
                "unobservable",
            ]
        )
        for r in report["diff"]["rows"]:
            out.writerow(
                [
                    r["elapsed_us"],
                    r["a"],
                    r["b"],
                    r["status"],
                    "|".join(c["stage"] for c in r["changes"]),
                    *(
                        r["metrics"].get(k, {}).get("pos_mm")
                        for k in ("driver_output", "controller_reference", "controller_feedback")
                    ),
                    dumps(r["unobservable"]),
                ]
            )
        write(folder / "diff.csv", table.getvalue())
    content = (
        dumps(packet_summary(report, logs))
        .replace("<", "\\u003c")
        .replace(">", "\\u003e")
        .replace("&", "\\u0026")
    )
    write(
        folder / "report.html",
        Path(__file__)
        .with_name("report.tpl")
        .read_text(encoding="utf-8")
        .replace("@@DATA@@", content),
    )
