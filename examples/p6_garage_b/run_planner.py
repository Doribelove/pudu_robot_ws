#!/usr/bin/env python3
"""Run the fixed garage queries with the P6 delivery and its external ROS benchmark base.

For offline inspection of the published results, run verify_results.py instead.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys

HERE = Path(__file__).resolve().parent
DELIVERY = HERE.parents[1] / "3YDL3-V13-P6-delivery"
PACKAGE = DELIVERY / "runtime" / "3YDL3-V13-L2"
MAP_ID = "diagnostic_layout_b_3w"


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def write_json(path, obj):
    with path.open("x", encoding="utf-8") as f:
        json.dump(obj, f, ensure_ascii=False, indent=2)
        f.write("\n")


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--output", type=Path, required=True, help="new directory outside the delivery")
    cli.add_argument("--bench-source", type=Path, required=True, help="V12 benchmark root (contains tools/)")
    cli.add_argument("--runtime-env", type=Path, required=True, help="trusted P6 base environment Bash file")
    cli.add_argument("--cpu", type=int, default=14)
    cli.add_argument("--domain", type=int, default=88)
    cli.add_argument("--rounds", type=int, default=3)
    cli.add_argument("--queries", nargs="+", help="optional subset, for example A2B-18 A2B-19")
    args = cli.parse_args()
    if not __debug__:
        cli.error("Run without -O. The delivery's own runtime checks require assertions.")
    out = args.output.resolve()
    bench = args.bench_source.resolve()
    runtime = args.runtime_env.resolve()
    if out.exists() or out.is_relative_to(DELIVERY):
        cli.error("Select a new output directory outside the frozen package.")
    if not runtime.is_file() or not (bench / "tools" / "crossmap_inputs.py").is_file():
        cli.error("Missing external runtime or benchmark base. See README.md.")
    if args.rounds < 1 or not 0 <= args.domain <= 232 or args.cpu not in os.sched_getaffinity(0):
        cli.error("Check round count, ROS domain and available logical CPU IDs.")
    subprocess.run([sys.executable, "-B", str(DELIVERY / "verify_delivery.py")], check=True)
    subprocess.run([sys.executable, "-B", str(HERE / "verify_results.py")], check=True)
    sys.dont_write_bytecode = True
    sys.path.insert(0, str(DELIVERY / "tools"))
    import run_static_regression as runner

    inputs = HERE / "queries.json"
    data = json.loads(inputs.read_text(encoding="utf-8"))
    for q in data["queries"]:
        q["id"] = q["query_id"]
    ids = [q["id"] for q in data["queries"]]
    if args.queries:
        if len(set(args.queries)) != len(args.queries) or set(args.queries) - set(ids):
            cli.error("Select unique IDs from A2B-01 through A2B-20.")
        ids = [name for name in ids if name in args.queries]
    out.mkdir(parents=True)
    poses = out / "poses.json"
    write_json(poses, data)
    folder = HERE / "map"
    yaml = folder / "garage_3w_b.yaml"
    image = folder / "garage_3w_b.pgm"
    registry = out / "registry.json"
    write_json(registry, {"maps": [dict(
        map_id=MAP_ID, kind="map_only", inputs=str(folder), map_yaml=str(yaml),
        query_file=str(poses), poses=data["queries"],
        input_sha256={str(f): sha(f) for f in (inputs, poses, image, yaml)}
    )]})

    # Bind the native, explicitly gated diagnostic map interface. Keep the release
    # flags and supervision logic; no historical map registry is overwritten.
    runner.B = bench
    original = runner.environment

    def environment(package):
        env = original(package)
        env.update(
            V13_RUNTIME_ENV=str(runtime), THREEYD_DIAGNOSTIC_REGISTRY=str(registry),
            THREEYD_BENCH_CPU=str(args.cpu), ROS_LOCALHOST_ONLY="1",
            ROS_LOG_DIR=str(out / "roslogs"),
            THREEYD_V12_PLANE_ROOT=str(out / "storage/planes"),
            THREEYD_V12_INDEX_ROOT=str(out / "storage/indices"),
        )
        return env

    runner.environment = environment
    results = []
    matches = 0
    for n in range(1, args.rounds + 1):
        batch = out / f"round{n}"
        result = runner.run_batch(PACKAGE, batch, MAP_ID, ids, args.domain)
        results.append(result)
        rows = [json.loads(line) for line in (batch / "runs.jsonl").read_text().splitlines()]
        if [r["query_id"] for r in rows] != ids:
            raise RuntimeError("Mismatch in replay order or sample count")
        for r in rows:
            identity = r["p6_runtime_identity"]
            if not (r["success"] and r["exact_endpoint_success"]
                    and identity["L2_planner_class"].endswith(".EventDStar")
                    and r["curve_l3"]["old_l3_calls"] == 0
                    and r["audit"]["valid"] and r["l3"]["costmap_update_acknowledged"]):
                continue
            matches += 1
    expected = args.rounds * len(ids)
    write_json(out / "replay.json", dict(exact_pass=matches, requested=expected, rounds=results))
    print(f"Exact validated P6 requests: {matches}/{expected}")
    return int(matches != expected)


if __name__ == "__main__":
    sys.exit(main())
