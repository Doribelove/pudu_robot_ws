# TriLayer Global Planner

ROS 2 Humble source packages for Ubuntu 22.04. This branch is intended for source indexing; official binary packages have not been released.

TriLayer preserves the original P6 three-layer planning pipeline: semantic/topological L1 guidance, native L2 planning, and L3 optimize–certify with independent continuous trajectory auditing. It does not replace failed P6 plans with a different algorithm or declare failed paths executable.

## Packages and interfaces

- `trilayer_global_planner`: installation entry and bounded map-only planning CLI.
- `trilayer_nav2_planner`: actual `nav2_core::GlobalPlanner` plugin for stock Humble `planner_server` / `ComputePathToPose`.
- `trilayer_planner_service`: private Unix-socket broker retaining real P6 sessions; identical caller snapshots reuse a worker, changed snapshots cold-rebuild in a fresh interpreter.
- `trilayer_p6_runtime`: original algorithm source closure and `plan_map`, validated `plan_semantic`, and persistent `P6Session` APIs.
- `trilayer_l1_core`, `trilayer_l3_core`, `trilayer_native_helpers`: independently testable semantic/topology, optimization/certification and native helpers.
- `trilayer_master_snapshot`, `trilayer_delta_codec`, `trilayer_costmap_bridge`: locked master snapshots, original delta encoding, and a separate validated topic cache. Topic caches are not master synchronization barriers.
- `trilayer_osqp_vendor`, `trilayer_clarabel_vendor`: pinned offline source builds of OSQP/QDLDL/Clarabel. No historical binary wheels are shipped.

The entry package pulls its planning dependency closure, not necessarily every optional package above. See package READMEs, dependency declarations and license inventories.

## Build and verify

Install stock Humble and the dependencies declared in the package manifests. Refresh the official index with `rosdep update --rosdistro humble` and run `rosdep install --from-paths src --ignore-src --rosdistro humble -y`. On Jammy, the official rules cover `python3-pybind11` and `python3-setuptools-scm`. The `cargo-latest` rule currently selects `cargo-1.91` and the matching compiler.

The reproducible build/test procedure is `release/ci/build-and-test.sh`. It builds both solver vendors from source, then the remaining packages, configures real solver-backed tests and runs them sequentially. It expects matching Ubuntu Jammy Rust and Cargo 1.91 packages and all manifest dependencies already installed. The dependency installer in the same directory deliberately only runs on disposable GitHub Actions runners; do not bypass that guard on a workstation.

Use the build and test output for the specific revision and architecture under review. The tests use synthetic maps.

## Running a local smoke test

In a disposable Humble environment, source `/opt/ros/humble/setup.bash` and the local install overlay if building from source. Use an unused domain and a new output directory. The [entry package](src/trilayer_global_planner/README.md) includes a direct invocation for a minimal Debian install and an example with `ros2 run`. The optional CLI packages for the examples are `ros-humble-ros2run`, `ros-humble-ros2lifecycle` and `ros-humble-ros2action`.

## Nav2 bringup

See [Nav2 integration instructions](src/trilayer_nav2_planner/README.md) and [service ownership and limits](src/trilayer_planner_service/README.md). The plugin never starts robot drivers or a controller. It snapshots its caller's actual master costmap and rejects a successful worker result if the caller map or footprint changed in flight.

The adapter currently supports map-only planning on nonrolling 0.05 m grids in frame `map`, with the documented fixed rectangular P6 body. Costs >=253, including unknown255, are hard obstacles; lower costs are integrity-bound but not used as soft optimization penalties. Semantic inputs and genuine incremental obstacle events are exposed through the Python API, not inferred from Nav2 costmap differences. Endpoint tolerances retain original P6 limits; no unverified connector segment is synthesized.

The broker defaults to 300 seconds. Explicit `--lifetime 0` or its installed persistent launch enables user-owned indefinite operation, while each request remains bounded. A minimum 512 MiB output-filesystem free-space guard fails closed; audit logs are never automatically deleted. Humble's synchronous planner interface has no immediate cancellation callback. Shutdown/timeout tests do not establish long-duration endurance.

## Provenance, license and release status

For this revision, use the manifest dependencies and the toolchain checks above. The archived Clarabel provenance describes an earlier Rust 1.85 evaluation. Its proposed rosdep mappings are obsolete. The two Python build keys in the OSQP manifest now resolve through the official Jammy rules. Bundled third-party license and attribution files are retained with the source and installed packages. The Clarabel vendor README describes the supplemental notices. Source indexing does not imply official binary-release approval.

The source baseline is `Doribelove/pudu_robot_ws` main `a98a639a8ac9b7b50c14f8a69c393706db4cc3ae`; frozen algorithm provenance and exact source changes are documented in individual packages. Public synthetic fixtures replace no historical private benchmark dataset. Unsupported research-only loaders remain explicitly guarded.

Original additions use the licenses declared by each package. Preserve all bundled third-party notices, including the SciPy-adapted BSD heap and the mixed OSQP/QDLDL/Clarabel source inventories. Do not interpret a wrapper's Apache-2.0 license as relicensing every dependency.

Remaining release gates include the RHEL 8 target decision, a Bloom release repository, rosdistro review, official builds and apt synchronization.

Maintainer: Doribelove <doribelove@gmail.com>.
