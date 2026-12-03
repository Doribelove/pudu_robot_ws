"""Regression checks for CI artifact pairing, metrics and exit status."""
from copy import deepcopy
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2] / 'examples/3ydl3_garage_b'
sys.path.insert(0, str(ROOT))
import compare_runs
from path_evidence import compare_paths


@pytest.fixture
def baseline():
    expected = json.loads((ROOT / 'expected.json').read_text())
    binding = json.loads((ROOT / 'map/binding.json').read_text())['input_sha256']
    rows = [dict(query=q, exact=True, actual_costmap_ack=True, curve_output_bound=True,
                 path_length_m=round(ref['path_length_m'], 6), path_file_sha256='a' * 64,
                 curvature_bound_1pm=round(ref['max_curvature_bound_1pm'], 6))
            for q, ref in expected['queries'].items()]
    identity = dict(version=expected['version'], map_id=expected['map_id'])
    return (dict(**identity, passed=10, total=10, cases=rows),
            dict(**identity, actual_query_order=list(expected['queries']), map_sha256=binding['optemap.pgm'],
                 queries_sha256=binding['queries.json']),
            dict(runs=10, success=10, exact_endpoint_success=10, tolerant_endpoint_success=0))


def report(a, b):
    return compare_runs.compare(a, b, 'before', 'after')


def test_changed_bytes_and_reordered_rows_pair_by_id(baseline):
    after = deepcopy(baseline)
    after[0]['cases'].reverse()
    after[0]['cases'][-1]['path_file_sha256'] = 'b' * 64
    text, issues = report(baseline, after)
    assert not issues
    assert '10 组的长度与曲率摘要均一致，1 组路径文件摘要有变化' in text
    assert f'| Q01 | {"a"*64} | {"b"*64}' in text


def test_duplicate_does_not_hide_missing_record(baseline):
    after = deepcopy(baseline)
    after[0]['cases'][1] = after[0]['cases'][0].copy()
    text, issues = report(baseline, after)
    assert issues and '配对 8/10' in text
    assert 'B Q01：出现 2 次' in text and 'B Q02：出现 0 次' in text


@pytest.mark.parametrize('value, exceeds', [(2.4, False), (2.500001, False), (2.500002, True)])
def test_curvature_uses_acceptance_threshold_including_tolerance(baseline, value, exceeds):
    after = deepcopy(baseline)
    after[0]['cases'][0]['curvature_bound_1pm'] = value
    text, issues = report(baseline, after)
    assert issues == exceeds
    assert ('超限' in text) == exceeds


@pytest.mark.parametrize('field, value, message', [
    ('path_length_m', float('nan'), 'invalid path_length_m'),
    ('curvature_bound_1pm', float('inf'), 'invalid curvature_bound_1pm'),
    ('curvature_bound_1pm', float('nan'), 'invalid curvature_bound_1pm'),
    ('path_file_sha256', 'invalid', 'invalid path_file_sha256'),
    ('actual_costmap_ack', 1, 'invalid actual_costmap_ack'),
])
def test_rejects_bad_record(baseline, field, value, message):
    after = deepcopy(baseline)
    after[0]['cases'][0][field] = value
    with pytest.raises(ValueError, match=message):
        report(baseline, after)


def test_rejects_unrelated_input_even_if_both_runs_agree(baseline):
    baseline[1]['queries_sha256'] = '0' * 64
    with pytest.raises(ValueError, match='queries_sha256'):
        report(baseline, baseline)


def test_reports_broken_ack_bad_length_and_counts(baseline):
    after = deepcopy(baseline)
    after[0]['cases'][0].update(path_length_m=1, actual_costmap_ack=False, exact=False)
    after[0]['passed'] = 9
    text, issues = report(baseline, after)
    assert issues and '路径长度超出' in text and 'B Q01：actual_costmap_ack = false' in text
    assert 'B：passed = 9' in text and '✓/✓/✓ → ✗/✗/✓' in text


def test_cli_loads_both_artifact_layouts_and_returns_exit_status(baseline, tmp_path):
    results = tmp_path / 'demo-results'
    (results / 'run').mkdir(parents=True)
    files = ['validation.json', 'run/protocol.json', 'run/summary.json']
    for name, data in zip(files, baseline):
        (results / name).write_text(json.dumps(data))
    out = tmp_path / 'comparison.md'
    args = [str(tmp_path), str(results), '-o', str(out)]
    assert compare_runs.main(args) == 0
    assert '配对 10/10' in out.read_text()
    with pytest.raises(SystemExit) as error:
        compare_runs.main(args + ['--compare-paths'])
    assert error.value.code == 2
    baseline[0]['cases'][0]['curvature_bound_1pm'] = 3.0
    (results / files[0]).write_text(json.dumps(baseline[0]))
    assert compare_runs.main(args) == 1
    assert 'B Q01：曲率上界 3.000000 m⁻¹ 超限' in out.read_text()
    (results / files[0]).unlink()
    with pytest.raises(SystemExit) as error:
        compare_runs.main(args)
    assert error.value.code == 2


def write_path_pair(tmp_path, a, b):
    versions = []
    for name, path in [('A', a), ('B', b)]:
        folder = tmp_path / name
        file = folder / 'run/cases/Q01_1/path.npy'
        file.parent.mkdir(parents=True)
        np.save(file, path)
        versions.append((folder, {'cases': [{'query': 'Q01', 'path_file_sha256':
                                            hashlib.sha256(file.read_bytes()).hexdigest()}]}))
    return (*versions[0], *versions[1])


def test_path_bytes_and_point_equality_are_distinct(tmp_path):
    points = np.array([[1., 2., 3.], [4., 5., 6.]])
    runs = write_path_pair(tmp_path, points, np.asfortranarray(points))
    assert runs[1] != runs[3]
    assert '| Q01 | 2 → 2 | 0 | 0 | 0 |' in compare_paths(*runs, ['Q01'])


def test_path_displacement_and_yaw_across_branch_cut(tmp_path):
    points = np.array([[0., 0., np.pi - 0.001], [0., 1., 0.]])
    after = points.copy()
    after[0] = [0.03, 0.04, -np.pi + 0.001]
    runs = write_path_pair(tmp_path, points, after)
    assert '| Q01 | 2 → 2 | 1 | 0.05 | 0.002 |' in compare_paths(*runs, ['Q01'])


def test_resampling_preserves_counts_without_index_matching(tmp_path):
    runs = write_path_pair(tmp_path, np.zeros((2, 3)), np.zeros((3, 3)))
    assert '| Q01 | 2 → 3 | 采样数不同 | — | — |' in compare_paths(*runs, ['Q01'])


@pytest.mark.parametrize('bad', ['sha', 'pickle', 'missing', 'nan', 'shape', 'format', 'complex'])
def test_unusable_raw_path_is_rejected(tmp_path, bad):
    good = np.zeros((2, 3))
    b = {'nan': np.full((2, 3), np.nan), 'shape': np.zeros((3, 2)),
         'pickle': np.array([object(), object()], dtype=object),
         'complex': np.array(good, dtype=complex)}.get(bad, good)
    runs = write_path_pair(tmp_path, good, b)
    file = runs[2] / 'run/cases/Q01_1/path.npy'
    if bad == 'sha':
        runs[3]['cases'][0]['path_file_sha256'] = '0' * 64
    elif bad == 'missing':
        file.unlink()
    elif bad == 'format':
        file.write_bytes(b'This is not an NPY file.')
        runs[3]['cases'][0]['path_file_sha256'] = hashlib.sha256(file.read_bytes()).hexdigest()
    with pytest.raises((FileNotFoundError, ValueError)):
        compare_paths(*runs, ['Q01'])
