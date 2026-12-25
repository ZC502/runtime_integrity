"""CLI uses dedicated new output directories to prevent stale evidence in CI."""

import argparse
import shutil
import sys
import tempfile
from pathlib import Path

from . import LIMITS, SCHEMA, VERSION
from .audit import FAIL, PASS, REVIEW, U, audit, status
from .calibration import calibrate, diff_limits, load_limits
from .demo import demo
from .diff import compare
from .evidence import evidence
from .export import dumps, export, save_json
from .io import Log, load_config


def parser():
    p = argparse.ArgumentParser(
        prog="ri-alpasim",
        description="Offline log evidence only. Does not certify safety or inspect model caches.",
    )
    p.add_argument("--version", action="version", version=VERSION)
    sub = p.add_subparsers(dest="mode", required=True)
    for cmd in ("audit", "diff", "calibrate", "demo"):
        a = sub.add_parser(cmd)
        a.add_argument("-o", "--out", type=Path, required=True, help="new or empty output folder")
        if cmd == "demo":
            continue
        a.add_argument("--config", type=Path, help="schedule JSON or AlpaSim user YAML")
        if cmd == "calibrate":
            a.add_argument("normal", type=Path, nargs="+")
            continue
        a.add_argument("baseline", type=Path)
        if cmd == "diff":
            a.add_argument("candidate", type=Path)
            a.add_argument("--config-b", type=Path)
            a.add_argument(
                "--offset-b-us",
                type=int,
                default=0,
                help="subtract from B elapsed time, no automatic lag fit",
            )
            a.add_argument(
                "--assume-same-scene", action="store_true", help="only for missing scene keys"
            )
        a.add_argument("--radius", type=int, default=2)
        a.add_argument("--calibration", type=Path)
        a.add_argument("--fail-on-review", action="store_true")
        a.add_argument(
            "--require",
            action="append",
            default=[],
            help="check key required at every step, repeat for multiple keys",
        )
        a.add_argument(
            "--note", default="", help="provenance note such as a fault injection label"
        )
    return p


def generate(a, out):
    if a.mode == "demo":
        p, q, c = demo(out)
        args = parser().parse_args(
            [
                "diff",
                str(p),
                str(q),
                "--config",
                str(c),
                "--note",
                "合成样例 · 第 17 次改选候选并同步参考轨迹，未重算车辆反馈。",
                "-o",
                str(out),
            ]
        )
        r = generate(args, out)
        if r["exit_code"] != 3 or r["first_stage"] != "driver_output":
            raise ValueError("demo did not reproduce the injected difference")
        return {**r, "mode": "demo", "exit_code": 0, "expected_diff_exit": 3}
    cfg = load_config(a.config)
    if a.mode == "calibrate":
        cal = calibrate([Log(path, cfg) for path in a.normal])
        save_json(out / "calibration.json", cal)
        return dict(
            mode=a.mode,
            status=REVIEW if cal["notes"][:-1] else PASS,
            exit_code=0,
            notes=cal["notes"],
        )
    if not 0 <= a.radius <= 20:
        raise ValueError("radius must be 0..20")
    logs = [Log(a.baseline, cfg)]
    if a.mode == "diff":
        logs.append(Log(a.candidate, load_config(a.config_b) if a.config_b else cfg))
    thresholds, cal = load_limits(a.calibration, logs)
    runs = {key: audit(g, thresholds) for key, g in zip("AB", logs)}
    d = (
        compare(*logs, diff_limits(thresholds), a.offset_b_us, a.assume_same_scene)
        if a.mode == "diff"
        else None
    )
    missing = []
    for key, r in runs.items():
        for name in a.require:
            if name not in r["coverage"] or r["coverage"][name].get(U, 0):
                missing.append(key + "/" + name)
    overall = status([r["status"] for r in runs.values()] + ([d["status"]] if d else []))
    # Differences are reviewable evidence. Only a named failed contract is FAIL.
    if (d is not None and not d["comparable"]) or missing:
        code = 4
        overall = U
    elif overall == FAIL:
        code = 1
    elif d and d["first"]:
        code = 3
    elif a.fail_on_review and overall == REVIEW:
        code = 5
    elif overall == U:
        code = 4
    else:
        code = 0
    r = dict(
        schema=SCHEMA,
        version=VERSION,
        mode=a.mode,
        status=overall,
        exit_code=code,
        scope="recorded_fields_only",
        note=a.note,
        limits=thresholds,
        calibration=cal,
        required=a.require,
        required_missing=missing,
        limitations=LIMITS,
        audits=runs,
        diff=d,
    )
    export(out, r, evidence(r, logs, a.radius), logs)
    first = (d or {}).get("first") or {}
    return dict(
        mode=a.mode,
        status=overall,
        exit_code=code,
        first_stage=first.get("stage"),
        elapsed_us=first.get("elapsed_us"),
        required_missing=missing,
    )


def main(args=None):
    a = parser().parse_args(args)
    dest = a.out.absolute()
    tmp = None
    try:
        if dest.exists() and (not dest.is_dir() or any(dest.iterdir())):
            raise ValueError("use a new or empty output directory to avoid stale reports")
        dest.parent.mkdir(parents=True, exist_ok=True)
        tmp = Path(tempfile.mkdtemp(prefix=".ri-", dir=dest.parent))
        result = generate(a, tmp)
        if dest.exists():
            dest.rmdir()
        tmp.rename(dest)
        tmp = None
        print(dumps({"schema": SCHEMA, **result, "out": str(dest)}))
        return result["exit_code"]
    except (
        ValueError,
        KeyError,
        OSError,
        TypeError,
        OverflowError,
        AttributeError,
        IndexError,
        ImportError,
    ) as exc:
        print(
            dumps({"schema": SCHEMA, "status": "INPUT_ERROR", "exit_code": 2, "detail": str(exc)}),
            file=sys.stderr,
        )
        return 2
    finally:
        if tmp is not None:
            shutil.rmtree(tmp, ignore_errors=True)


if __name__ == "__main__":
    raise SystemExit(main())
