#!/usr/bin/env python3
"""Offline checks of the published P6 garage B snapshot (Python 3.8+, stdlib).

Recompute geometry, hashes and statistics from exported samples. The continuous
curve certificate and Nav2 map acknowledgement are recorded planner outputs.
Checking their values here does not re-run ROS or certify a new trajectory.
"""
import csv
import hashlib
import json
import math
from pathlib import Path
import struct
import sys

ROOT = Path(__file__).resolve().parent
MAP_HASH = "57d9478dc1209e07b80dcc213342d20cfcda880fc247ceeab32321c978b79bd4"
QUERY_HASH = "cec16e10c0a3b323802ffe03a7713dadae78e06d18b52a20750972a0e75e6e26"
IDS = [f"A2B-{n:02d}" for n in range(1, 21)]
ROUNDS = (1, 2, 3)
# Hash the 20 binary path digests in ID order, and 60 float64 wall times in run order.
PATHS_HASH = "418a7859ae0d5d344f10bb27c1e1dcbb2dd8eb5d48c63bf8a246ca6e19091724"
WALL_HASH = "6a55c1187384cdd7fa2b7eeda39008a09d1800c1a38b6d5c58b12b83a48b199d"


def require(ok, message):
    if not ok:
        raise ValueError(message)


def near(actual, expected, label):
    a, b = float(actual), float(expected)
    require(math.isfinite(a) and math.isfinite(b) and
            math.isclose(a, b, rel_tol=1e-11, abs_tol=1e-9),
            f"{label}: got {a}, expected {b}")


def checked_file(name, digest):
    raw = (ROOT / name).read_bytes()
    require(hashlib.sha256(raw).hexdigest() == digest, f"{name}: SHA-256 mismatch")
    return raw


def table(name):
    with (ROOT / "results" / name).open(encoding="utf-8-sig", newline="") as f:
        return list(csv.DictReader(f))


def path_digest(points):
    # Recover the original NumPy v1.0 header and row-major little-endian doubles.
    hdr = ("{'descr': '<f8', 'fortran_order': False, 'shape': (%d, 3), }" %
           len(points)).encode("ascii")
    sha = hashlib.sha256(b"\x93NUMPY\x01\x00v\x00" + hdr.ljust(117) + b"\n")
    for pose in points:
        sha.update(struct.pack("<3d", *pose))
    return sha.digest()


def check_path(query, row, pixels):
    name = query["query_id"]
    filename = f"results/paths/{name}.csv"
    require(row["path"] == filename and row["zone"] == query["category"], name)
    with (ROOT / filename).open(encoding="utf-8-sig", newline="") as f:
        reader = csv.reader(f)
        require(next(reader, None) == ["x_m", "y_m", "yaw_rad"], f"{name}: path header")
        pts = [tuple(map(float, p)) for p in reader]
    require(len(pts) == int(row["points"]) >= 2, f"{name}: point count")
    for i, pose in enumerate(pts):
        require(len(pose) == 3 and all(map(math.isfinite, pose)), f"{name}: pose {i}")
        x, y, _ = pose
        col = math.floor((x + 56.275) / 0.05)
        line = 7123 - math.floor((y + 178.1) / 0.05)
        require(0 <= line < 7124 and 0 <= col < 2251 and pixels[line*2251 + col] == 255,
                f"{name}: centre outside free space at sample {i}")
    for key, pose, fields in [("start", pts[0], ("ax", "ay", "ayaw")),
                               ("goal", pts[-1], ("bx", "by", "byaw"))]:
        for index, field in enumerate(fields):
            near(pose[index], query[key][index], f"{name}: {field}")
            near(row[field], pose[index], f"{name}: query CSV {field}")
    digest = path_digest(pts)
    require(digest.hex() == row["sha256"], f"{name}: path hash mismatch")
    length = math.fsum(math.dist(a[:2], b[:2]) for a, b in zip(pts, pts[1:]))
    near(length, row["length_m"], f"{name}: length")
    near(math.dist(pts[0][:2], pts[-1][:2]), row["euclid_m"], f"{name}: endpoint distance")
    near(float(row["inside_m"]) + float(row["outside_m"]), length, f"{name}: lane lengths")
    near(float(row["inside_m"]) / length, row["inside_ratio"], f"{name}: lane ratio")
    near(length / float(row["grid_ref_m"]), row["ratio"], f"{name}: length ratio")
    require(0 <= float(row["k_sample"]) <= float(row["k_bound"]) <= 2.5,
            f"{name}: curvature bound")
    require(0 < float(row["gap_m"]) < math.inf, f"{name}: sampled body clearance")
    require(all(row[k] == "True" for k in ("success", "exact", "costmap_match")),
            f"{name}: success, exact endpoint or costmap check")
    return digest


def percentile(values, p):
    ordered = sorted(values)
    x = p * (len(ordered) - 1) / 100
    lo = math.floor(x)
    return ordered[lo] + (x - lo) * (ordered[math.ceil(x)] - ordered[lo])


def check_stats(rows, summary, group):
    for key, record in summary.items():
        values = [float(row[key]) for row in rows]
        expected = {"min": min(values), "max": max(values), "sum": math.fsum(values),
                    "mean": math.fsum(values)/len(values)}
        for p in (50, 95, 99):
            expected[f"p{p}"] = percentile(values, p)
        for stat, value in expected.items():
            near(record[stat], value, f"{group}.{key}.{stat}")


def main():
    pgm = checked_file("map/garage_3w_b.pgm", MAP_HASH)
    checked_file("map/garage_3w_b.yaml",
                 "aa8af78d275965c0d7de511ca357ea0ca0941a5af7df467cfd1f98be6ca2b08a")
    checked_file("map/aisles.pgm",
                 "33f83e09a005537e3a1a03e5b6e8a89247b2356cc01af169bf531b43732336e1")
    pixels = memoryview(pgm)[-2251*7124:]
    original = json.loads(checked_file("queries.json", QUERY_HASH))
    summary = json.loads((ROOT/"results/summary.json").read_text(encoding="utf-8"))
    require(original["map_hash"] == summary["map_sha"] == MAP_HASH and
            summary["query_sha"] == QUERY_HASH, "Input bindings")
    per_query, runs = table("queries.csv"), table("runs.csv")
    require([q["query_id"] for q in original["queries"]] == IDS and
            [q["id"] for q in per_query] == IDS, "Expected 20 ordered queries")
    require([(int(r["round"]), r["id"]) for r in runs] ==
            [(n, key) for n in ROUNDS for key in IDS], "Expected three ordered rounds")
    digests = hashlib.sha256()
    for i, (query, item) in enumerate(zip(original["queries"], per_query)):
        digests.update(check_path(query, item, pixels))
        triplet = runs[i::len(IDS)]
        require(int(item["ok"]) == len(triplet), f"{item['id']}: success count")
        for n, run in zip(ROUNDS, triplet):
            for key in item.keys() & run.keys():
                require(item[key] == run[key], f"{item['id']} round {n}: {key}")
            near(run["wall_ms"], item[f"r{n}_ms"], f"{item['id']} round {n}: time")
        near(item["p50_ms"], percentile([float(r["wall_ms"]) for r in triplet], 50),
             f"{item['id']}: median")
    require(digests.hexdigest() == PATHS_HASH, "Frozen path digests")
    wall = [float(r["wall_ms"]) for r in runs]
    require(hashlib.sha256(struct.pack("<60d", *wall)).hexdigest() == WALL_HASH,
            "Frozen request times")
    require(summary["n"] == summary["ok"] == summary["exact"] == len(runs), "Exact count")
    check_stats(runs, summary["all"], "all")
    check_stats(runs[:len(IDS)], summary["unique"], "first round")
    require(len(summary["perRound"]) == len(ROUNDS), "Round summary count")
    for i, group in enumerate(summary["perRound"], 1):
        check_stats([r for r in runs if int(r["round"]) == i], group, f"round {i}")
    for zone in ("left", "right", "cross"):
        check_stats([r for r in runs if r["zone"] == zone], summary["byZone"][zone], zone)
    print("PASS: map, poses, 20 paths, 60/60 exact requests and summary statistics")
    print("Wall time (s):", "  ".join(
        f"P{p}={percentile(wall, p)/1000:.3f}" for p in (50, 95, 99)))


if __name__ == "__main__":
    try:
        main()
    except (ValueError, KeyError, OSError, TypeError, ArithmeticError, csv.Error) as error:
        sys.exit(f"FAIL: {error}")
