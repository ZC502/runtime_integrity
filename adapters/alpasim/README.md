# runtime_integrity · AlpaSim adapter

**v0.1.0-alpha** · Offline, read-only ASL regression checks. See [中文使用说明](docs/START_CN.md) and [report schema](docs/report.schema.json).

Open **examples/official_driver_change/report.html** directly in a browser. A comes from the upstream integration test. B changes the returned candidate at decision 27 and updates the corresponding rig reference in memory before writing a local copy. Downstream feedback is deliberately retained. This is an injected difference in one recording. No simulator or model ran for B.

## A question for a regression

Two logs can each have a correctly transferred trajectory while the Driver returns different plans. Inspect the first observed difference, compare unordered candidate sets with one-to-one matching, and check the controller reference and feedback at that decision. Each result carries indices into the original logs. Geometry agreement only suggests a candidate match. The adapter cannot see which tensor a model consumed.

## Try it

Use Python 3.10 or newer in this directory. The core accepts the bundled v0 descriptor with compatible fields. No ROS, PX4, GPU, simulator or model weights are needed for this adapter.

```sh
python -m pip install -r requirements.txt
python -m ri_alpasim demo -o try_demo
python -m ri_alpasim audit examples/demo/A.asl --config examples/demo/schedule.json -o try_audit
python -m ri_alpasim diff examples/demo/A.asl examples/demo/B.asl --config examples/demo/schedule.json --radius 2 -o try_diff
```

The demo wrapper validates an intentional divergence and returns 0 on success. The direct diff returns **3** for this example. Use a fresh output folder per job. The packaged wheel also installs the `ri-alpasim` console command. `COLCON_IGNORE` isolates the adapter from ROS builds.

## What the evidence means

- `report.json` follows `ri.alpasim/1.0`. Read `diff.comparable`, `diff.first`, `diff.coverage`, `diff.rows[].unobservable` and the per-log coverage together. PASS describes only the named checks on observed fields. A missing internal signal stays UNOBSERVABLE.
- `evidence.json` contains a local window of decoded numeric requests, candidate trajectories, transforms, feedback, record numbers, byte spans and file hashes. Keep the original ASL, scenario and configuration for full replay. Evidence may include sensitive locations. Share only after review.
- `report.html` is a standalone Chinese viewer with navigation and per-waypoint distance plots. `decisions.csv` and `diff.csv` are for tabular analysis. There is no change to the upstream services.
- Codes 0, 1, 2, 3, 4 and 5 mean success, explicit contract violation, invalid input, observed difference, unavailable comparison/required check, and user-requested review gate. The detailed precedence is in the Chinese guide.
- P0 targets serialized Driver decision windows. It has no private model-cache access, network timing, Cosmos commit attribution, semantic error classification, or Git bisection. A first difference can be expected under a policy or seed change. Validate repeated baseline runs before converting differences to release gates.

## Verification

```sh
python -m unittest discover -s tests -v
python tools/verify_fixture.py /path/to/rollout.asl -o controlled_test
```

The bundled synthetic pair has token bytes for testing identical content, not decodable camera images. The optional official test uses the [pinned NVIDIA LFS object](https://github.com/NVlabs/alpasim/blob/8f5b8941db56cf3aaaa6bfdb5f5a565ed35fc90d/src/runtime/tests/data/integration/rollout.asl) as `RI_ASL`. Its SHA-256 is verified. The full official ASL is not redistributed. The verifier uses a temporary directory and writes only derived results to the specified output. See [verification notes](docs/VERIFICATION_CN.md).

## Sources

The adapter is an independent extension of the supplied runtime_integrity repository. The ROS implementation is preserved. The PX4 observer was reviewed for mode and freshness semantics. No flight control code or load-shedding action is enabled.

The binary descriptor is generated from [NVlabs/alpasim v0 definitions](https://github.com/NVlabs/alpasim/tree/8f5b8941db56cf3aaaa6bfdb5f5a565ed35fc90d/src/grpc/alpasim_grpc/v0) under Apache-2.0. See ALPASIM_LICENSE.txt and NOTICE. NVIDIA and the upstream maintainers have not endorsed this adapter.

