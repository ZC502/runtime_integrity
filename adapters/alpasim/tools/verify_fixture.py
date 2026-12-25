"""Reproduce the pinned integration experiment without loading a model or connecting to the network."""

import argparse
import hashlib
import json
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from ri_alpasim.__main__ import main
from ri_alpasim.audit import DEFAULTS, audit
from ri_alpasim.demo import alternative
from ri_alpasim.diff import compare
from ri_alpasim.io import Log, copy_mutated, load_config

PIN = "237d6b55f4da5b0610f1b8b1e940f52d9efdc9e39c8ca2b35c5b5285ebefdc1f"


def verify(src, out):
    if hashlib.sha256(src.read_bytes()).hexdigest() != PIN:
        raise ValueError("Use the pinned LFS rollout.asl, not a pointer file or another trace.")
    out.mkdir(parents=True, exist_ok=True)
    if any(out.iterdir()):
        raise ValueError("Choose an empty output directory")
    cfg = ROOT / "examples/integration.json"
    g = Log(src, load_config(cfg))
    single = audit(g, DEFAULTS)
    key = g.steps[26]
    if single["status"] != "PASS":
        raise AssertionError(single["coverage"])
    cases = []

    def record(name, y, expected):
        ar = audit(y, DEFAULTS)
        diff = compare(g, y, DEFAULTS)
        first = diff["first"] or {}
        obs = (first.get("stage"), first.get("elapsed_us"))
        if obs != (expected, 3_000_000 if expected else None):
            raise AssertionError((name, obs))
        cases.append(
            dict(
                case=name,
                expected=expected,
                first=first or None,
                changed_steps=diff["changed_steps"],
                audit=ar["status"],
                unobserved=diff["rows"][26]["unobservable"],
            )
        )

    record("A/A independent read", Log(src, g.cfg), None)
    with tempfile.TemporaryDirectory() as tmp:

        def test(name, expected, i, func):
            target = Path(tmp) / (name + ".asl")

            def edit(j, e):
                if i == j:
                    return func(e)

            copy_mutated(src, target, edit)
            record(name, Log(target, g.cfg), expected)

        dr = key["records"]["driver_return"]["index"]
        ctrl = key["records"]["controller_request"]["index"]
        cid = "camera_front_wide_120fov"
        cam = key["obs"][cid]["record"]["index"]
        prev = g.steps[25]["obs"][cid]["record"]["index"]
        from ri_alpasim.io import blocks

        raw = next(
            e.driver_camera_image.camera_image.image_bytes
            for loc, e in blocks(src)
            if loc["index"] == prev
        )

        def repeat(e):
            e.driver_camera_image.camera_image.image_bytes = raw

        def change(e):
            e.controller_request.planned_trajectory_in_rig.poses[10].pose.vec.y += 0.1

        def permute(e):
            e.driver_return.debug_info.sampled_trajectories.reverse()

        def candidates(e):
            e.driver_return.debug_info.sampled_trajectories[1].poses[-1].pose.vec.y += 0.5

        def flip(e):
            q = e.driver_return.trajectory.poses[12].pose.quat
            for a in "xyzw":
                setattr(q, a, -getattr(q, a))

        def remove(e):
            e.driver_camera_image.camera_image.ClearField("image_bytes")

        def feedback(e):
            e.controller_return.pose_local_to_rig.pose.vec.y += 0.05

        test("missing_frame", "camera_time", cam, lambda _: False)
        test("duplicate_content", "camera_bytes", cam, repeat)
        test("no_bytes", None, cam, remove)
        if "camera_bytes/" + cid not in cases[-1]["unobserved"]:
            raise AssertionError("missing content must remain unknown")
        test("candidate_permutation", None, dr, permute)
        test("full_quaternion_negation", None, dr, flip)
        test("unused_candidate_change", "candidate_set", dr, candidates)
        test("reference_shift", "controller_reference", ctrl, change)
        test(
            "controller_response_shift",
            "controller_feedback",
            key["records"]["controller_return"]["index"],
            feedback,
        )
        target = Path(tmp) / "controlled_B.asl"
        alternative(src, target, 27, 0)
        record("driver_change", Log(target, g.cfg), "driver_output")
        rc = main(
            [
                "diff",
                str(src),
                str(target),
                "--config",
                str(cfg),
                "--note",
                "受控注入实验 · A 为官方测试回放。B 仅在第 27 次更换返回候选并同步控制器参考，未重跑闭环。",
                "-o",
                str(out / "driver_change"),
            ]
        )
        if rc != 3:
            raise AssertionError(rc)
    results = dict(
        source_sha256=PIN,
        scope="one recorded trace with controlled mutations, not independent simulations",
        cases=cases,
    )
    (out / "injection_results.json").write_text(
        json.dumps(results, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    print("Verified", len(cases), "checks")


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("asl", type=Path)
    p.add_argument("-o", "--out", type=Path, required=True)
    a = p.parse_args()
    verify(a.asl, a.out)
