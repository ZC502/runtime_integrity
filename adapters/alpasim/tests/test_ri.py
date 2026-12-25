"""Small deterministic ASL fixtures. Optional pinned NVIDIA integration test via RI_ASL."""

import contextlib
import hashlib
import io
import json
import os
import tempfile
import unittest
from pathlib import Path

import numpy as np

from ri_alpasim.__main__ import main
from ri_alpasim.audit import DEFAULTS, FAIL, PASS, REVIEW, U, audit
from ri_alpasim.calibration import calibrate, load_limits
from ri_alpasim.demo import DEMO_CFG, alternative, fill, synthetic
from ri_alpasim.diff import compare
from ri_alpasim.geometry import pose
from ri_alpasim.io import Log, copy_mutated, load_config, schema


class Checks(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.a = self.root / "a.asl"
        self.b = self.root / "b.asl"
        self.cfg = self.root / "cfg.json"
        self.cfg.write_text(json.dumps(DEMO_CFG))
        self.out = self.root / "out"
        synthetic(self.a, n=9)
        self.x = self.run_log(self.a)

    def run_log(self, f, conf=None):
        g = Log(f, load_config(self.cfg) if conf is None else conf)
        g.audit = audit(g, DEFAULTS)
        return g

    def change(self, key, fn, dec=4, cfg=None):
        r = self.x.steps[dec - 1]
        k = (r["obs"]["front"]["record"] if key == "driver_camera_image" else r["records"][key])[
            "index"
        ]

        def edit(i, e):
            if k == i:
                return fn(getattr(e, key))

        copy_mutated(self.a, self.b, edit)
        return self.run_log(self.b, cfg)

    def diff(self, y):
        return compare(self.x, y, DEFAULTS)

    def invoke(self, *args):
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            return main([str(z) for z in args])

    def test_require_missing_bytes(self):
        def omit(v):
            v.camera_image.ClearField("image_bytes")

        self.change("driver_camera_image", omit)
        self.assertEqual(
            self.invoke("diff", self.a, self.b, "--require", "camera_bytes/front", "-o", self.out),
            4,
        )

    def test_demo_exit(self):
        self.assertEqual(self.invoke("demo", "-o", self.out), 0)
        self.assertEqual(json.loads((self.out / "report.json").read_text())["exit_code"], 3)

    def test_a_a(self):
        self.assertEqual(self.diff(self.x)["status"], PASS)
        self.assertIsNone(self.diff(self.x)["first"])
        self.assertEqual(self.x.audit["coverage"]["model_consumed_frames"], {U: 9})
        self.assertEqual(self.x.audit["coverage"]["tracking"], {U: 9})
        self.assertEqual(self.x.audit["trends"]["front"]["status"], U)

    def test_reference_change(self):
        def shift(c):
            c.planned_trajectory_in_rig.poses[3].pose.vec.y += 0.1

        y = self.change("controller_request", shift)
        f = self.diff(y)["first"]
        self.assertEqual((f["a"], f["stage"]), (4, "controller_reference"))
        self.assertAlmostEqual(f["changes"][0]["pos_mm"], 100, places=3)
        self.assertEqual(y.audit["status"], REVIEW)
        self.assertEqual(
            self.run_log(self.b, {**load_config(self.cfg), "strict": True}).audit["status"], FAIL
        )

    def test_full_sign_flip_in_middle(self):
        def flip(b):
            for p in b.trajectory.poses:
                q = p.pose.quat
                for j in "xyzw":
                    setattr(q, j, -getattr(q, j))

        y = self.change("driver_return", flip)
        self.assertIsNone(self.diff(y)["first"])
        self.assertEqual(y.audit["status"], PASS)

    def test_full_sign_flip_reference_anchor(self):
        def flip(x):
            x.trajectory.poses[0].pose.quat.w = -1

        def edit(i, e):
            if e.WhichOneof("log_entry") == "driver_ego_trajectory":
                flip(e.driver_ego_trajectory)

        copy_mutated(self.a, self.b, edit)
        self.assertIsNone(self.diff(self.run_log(self.b))["first"])

    def test_partial_sign_flip_real_rotation(self):
        p = schema()().controller_request.state.pose
        fill(p, 0, 0, 0.5)
        a = pose(p)
        p.quat.z *= -1
        self.assertFalse(np.allclose(a, pose(p)))

    def test_candidate_permutation(self):
        def perm(b):
            b.debug_info.sampled_trajectories.reverse()

        d = self.diff(self.change("driver_return", perm))
        self.assertIsNone(d["first"])
        self.assertEqual(d["rows"][3]["candidate_assignment"]["map_a_to_b"], [2, 1, 0])

    def test_candidate_only(self):
        def alt(b):
            b.debug_info.sampled_trajectories[2].poses[-1].pose.vec.y += 0.3

        f = self.diff(self.change("driver_return", alt))["first"]
        self.assertEqual(f["stage"], "candidate_set")
        self.assertEqual(len(f["changes"]), 1)

    def test_equal_set_new_output(self):
        alternative(self.a, self.b, 4, 1)
        y = self.run_log(self.b)
        self.assertEqual(y.audit["status"], PASS)
        f = self.diff(y)["first"]
        self.assertEqual(f["changes"][0]["subtype"], "same_set_different_return")
        self.assertEqual(f["elapsed_us"], 300000)

    def test_empty_debug_is_unknown(self):
        y = self.change("driver_return", lambda b: b.ClearField("debug_info"))
        self.assertEqual(y.steps[3]["row"]["checks"]["driver_samples"]["status"], U)
        self.assertIn("candidate_set", self.diff(y)["rows"][3]["unobservable"])

    def test_no_controller_return(self):
        y = self.change("controller_return", lambda v: False)
        self.assertEqual(y.steps[3]["row"]["checks"]["tracking"]["status"], U)
        self.assertIn("controller_feedback", self.diff(y)["rows"][3]["unobservable"])
        self.assertEqual(y.steps[4]["row"]["checks"]["tracking"]["pos_mm"], 0)

    def test_content_only(self):
        def reuse(c):
            c.camera_image.image_bytes = b"synthetic-token-2"

        y = self.change("driver_camera_image", reuse)
        c = y.steps[3]["row"]["checks"]
        self.assertEqual((c["content"]["status"], c["frame_time"]["status"]), (REVIEW, PASS))
        self.assertEqual(self.diff(y)["first"]["stage"], "camera_bytes")
        self.assertNotIn(FAIL, y.audit["coverage"]["content"])

    def test_suppressed_stationary_repeat(self):
        def edit(i, e):
            if i == self.x.steps[3]["obs"]["front"]["record"]["index"]:
                e.driver_camera_image.camera_image.image_bytes = b"synthetic-token-2"
            if e.WhichOneof("log_entry") == "controller_request":
                e.controller_request.state.state.linear_velocity.x = 0

        copy_mutated(self.a, self.b, edit)
        g = self.run_log(self.b, {**load_config(self.cfg), "static_review": False})
        self.assertEqual(
            g.steps[3]["row"]["camera"]["front"]["repeat"]["reason"],
            "static_repeat_review_suppressed",
        )

    def test_reference_only_camera(self):
        def ref(c):
            z = c.camera_image
            z.ClearField("image_bytes")
            z.image_reference.render_id = (
                "no-such"
                if z.image_reference.DESCRIPTOR.fields_by_name["render_id"].type == 9
                else 1
            )

        y = self.change("driver_camera_image", ref)
        self.assertEqual(y.steps[3]["row"]["checks"]["content"]["status"], U)
        self.assertIn("camera_bytes/front", self.diff(y)["rows"][3]["unobservable"])

    def test_camera_gap(self):
        y = self.change("driver_camera_image", lambda v: False)
        self.assertEqual(y.steps[3]["row"]["camera"]["front"]["freshness"]["extra_age_us"], 100000)
        self.assertEqual(self.diff(y)["first"]["stage"], "camera_time")

    def test_phase_and_legitimate_reuse(self):
        def skip(i, e):
            if (
                e.WhichOneof("log_entry") == "driver_camera_image"
                and e.driver_camera_image.camera_image.frame_end_us % 200000
            ):
                return False

        copy_mutated(self.a, self.b, skip)
        cfg = load_config(self.cfg)
        cfg["cameras"]["front"]["period_us"] = 200000
        y = self.run_log(self.b, cfg)
        self.assertEqual(y.audit["coverage"]["frame_time"], {PASS: 9})
        self.assertEqual(y.steps[1]["row"]["camera"]["front"]["freshness"]["age_us"], 100000)

    def test_no_config_degrades(self):
        y = self.run_log(self.a, load_config())
        self.assertEqual(y.audit["coverage"]["selection_time"], {U: 9})
        self.assertEqual(y.audit["coverage"]["frame_time"], {U: 9})

    def test_delayed_plan(self):
        synthetic(self.b, n=9, delay=100000)
        y = self.run_log(self.b, {**load_config(self.cfg), "planner_delay_us": 100000})
        self.assertEqual(y.audit["coverage"]["selection_time"], {PASS: 9})
        self.assertEqual(y.audit["coverage"]["transform"], {PASS: 9})
        self.assertEqual(self.run_log(self.b).audit["coverage"]["selection_time"][REVIEW], 8)

    def test_decision_gap_not_row_shift(self):
        synthetic(self.b, n=7)
        d = self.diff(self.run_log(self.b))
        self.assertEqual((d["first"]["a"], d["first"]["b"]), (8, None))
        self.assertEqual(d["unpaired"], 2)

    def test_shifted_epoch(self):
        synthetic(self.b, n=9, start=99_000_000)
        self.assertIsNone(self.diff(self.run_log(self.b))["first"])

    def test_unnamed_scene(self):
        synthetic(self.b, n=9, scene="")
        y = self.run_log(self.b)
        self.assertEqual(self.diff(y)["status"], U)
        self.assertEqual(compare(self.x, y, DEFAULTS, assume=True)["status"], PASS)

    def test_wrong_scene(self):
        synthetic(self.b, n=9, scene="B")
        self.assertEqual(
            self.invoke("diff", self.a, self.b, "--assume-same-scene", "-o", self.out), 4
        )
        self.assertFalse(json.loads((self.out / "report.json").read_text())["diff"]["comparable"])

    def test_histories_and_trend(self):
        synthetic(self.b, n=310)
        z = self.run_log(self.b)
        r = audit(z, {**DEFAULTS, "slope_ms_s": 0.2})
        self.assertEqual(r["trends"]["front"]["status"], PASS)
        self.assertEqual(r["trends"]["front"]["slope_ms_s"], 0.0)

    def test_timed_actuation_coverage(self):
        def edit(i, e):
            if e.WhichOneof("log_entry") not in ("controller_request", "driver_return"):
                return
            v = getattr(e, e.WhichOneof("log_entry"))
            t = 10000000 + ((i) // 7) * 100000
            v.actuation_commands.commands.add(timestamp_us=t)
            v.actuation_commands.commands.add(
                timestamp_us=t
                + (
                    100000
                    if i != self.x.steps[2]["records"]["controller_request"]["index"]
                    else 50000
                )
            )

        copy_mutated(self.a, self.b, edit)
        self.assertEqual(self.invoke("audit", self.b, "--config", self.cfg, "-o", self.out), 1)
        g = self.run_log(self.b)
        self.assertEqual(g.steps[2]["row"]["checks"]["selection_time"]["status"], FAIL)
        self.assertEqual(g.steps[1]["row"]["checks"]["selection_time"]["status"], PASS)

    def test_calibration_reuse_guard(self):
        synthetic(self.b, n=9, start=21_000_000)
        y = self.run_log(self.b)
        with self.assertRaises(ValueError):
            calibrate([self.x, self.x])
        r = calibrate([self.x, y])
        p = self.root / "cal.json"
        p.write_text(json.dumps(r))
        with self.assertRaises(ValueError):
            load_limits(p, [self.x])
        c = self.root / "c.asl"
        synthetic(c, n=9, start=22_000_000)
        lim, _ = load_limits(p, [self.run_log(c)])
        self.assertEqual(lim["tracking_mm"], 1.0)

    def test_truncation(self):
        self.b.write_bytes(self.a.read_bytes()[:-1])
        self.assertEqual(self.invoke("audit", self.b, "-o", self.out), 2)
        self.assertFalse(self.out.exists())

    def test_report_bundle(self):
        alternative(self.a, self.b, 4, 1)
        self.assertEqual(
            self.invoke(
                "diff",
                self.a,
                self.b,
                "--config",
                self.cfg,
                "--radius",
                1,
                "--note",
                "</script><script>1",
                "-o",
                self.out,
            ),
            3,
        )
        self.assertEqual(len(json.loads((self.out / "evidence.json").read_text())["windows"]), 3)
        self.assertNotIn("</script><script>1", (self.out / "report.html").read_text())
        self.assertEqual(self.invoke("diff", self.a, self.b, "-o", self.out), 2)

    def test_require_actual(self):
        self.assertEqual(
            self.invoke("audit", self.a, "--require", "model_consumed_frames", "-o", self.out), 4
        )

    def test_review_exit(self):
        def shift(c):
            c.planned_trajectory_in_rig.poses[3].pose.vec.y += 0.1

        self.change("controller_request", shift)
        self.assertEqual(self.invoke("audit", self.b, "--fail-on-review", "-o", self.out), 5)

    def test_empty_return_missing_evidence(self):
        y = self.change("driver_return", lambda x: False)
        self.assertEqual(y.steps[3]["row"]["checks"]["transform"]["status"], U)
        self.assertEqual(y.steps[4]["row"]["checks"]["transform"]["status"], PASS)

    def test_no_raw_blob(self):
        self.assertEqual(self.invoke("audit", self.a, "-o", self.out), 0)
        for p in self.out.iterdir():
            self.assertNotIn(b"synthetic-token-", p.read_bytes())

    def test_read_bad_config(self):
        self.cfg.write_text('{"planner_delay_us":-1}')
        with self.assertRaises(ValueError):
            load_config(self.cfg)

    def test_control_new_legacy(self):
        self.assertTrue(all(s["executed"] is not None for s in self.x.steps))
        self.assertTrue(all(s["row"]["ground_delta"]["pos_mm"] < 0.01 for s in self.x.steps))

    def test_change_inside_run(self):
        k, j = (
            self.x.steps[3]["records"]["driver_request"]["index"],
            self.x.steps[4]["records"]["driver_request"]["index"],
        )
        copy_mutated(self.a, self.b, lambda i, e: False if k <= i < j else None)
        d = self.diff(self.run_log(self.b))
        self.assertEqual((d["first"]["a"], d["unpaired"]), (4, 1))
        self.assertEqual((d["rows"][4]["a"], d["rows"][4]["b"]), (5, 4))


@unittest.skipUnless(os.getenv("RI_ASL"), "Set RI_ASL to the pinned NVIDIA fixture")
class Official(unittest.TestCase):
    def test_integration(self):
        root = Path(__file__).resolve().parents[1]
        p = Path(os.environ["RI_ASL"])
        self.assertEqual(
            hashlib.sha256(p.read_bytes()).hexdigest(),
            "237d6b55f4da5b0610f1b8b1e940f52d9efdc9e39c8ca2b35c5b5285ebefdc1f",
        )
        g = Log(p, load_config(root / "examples/integration.json"))
        r = audit(g, DEFAULTS)
        self.assertEqual(r["coverage"]["transform"], {PASS: 60})
        self.assertEqual(r["coverage"]["driver_samples"], {PASS: 46, U: 14})
        self.assertEqual(sum(x["checks"]["driver_samples"]["count"] for x in r["rows"]), 368)
        self.assertEqual(sum(x["controller_points"] for x in r["rows"]), 3704)
        self.assertAlmostEqual(
            max(x["checks"]["transform"]["pos_mm"] for x in r["rows"]), 0.048370206, places=6
        )
        self.assertIsNone(compare(g, g, DEFAULTS)["first"])
        with tempfile.TemporaryDirectory() as d:
            f = Path(d) / "b.asl"
            alternative(p, f, 27, 0)
            y = Log(f, g.cfg)
            self.assertEqual(audit(y, DEFAULTS)["status"], PASS)
            z = compare(g, y, DEFAULTS)
            self.assertEqual((z["first"]["elapsed_us"], z["changed_steps"]), (3000000, 1))
            self.assertEqual(z["first"]["changes"][0]["subtype"], "same_set_different_return")
            self.assertAlmostEqual(z["first"]["changes"][0]["pos_mm"], 1552.96765, places=3)


if __name__ == "__main__":
    unittest.main()
