"""Public-input integrity and fail-closed result tests; no ROS nodes required."""
from pathlib import Path
import importlib.util
import json
import shutil
import sys
from types import SimpleNamespace
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2] / 'examples/3ydl3_garage_b'
sys.path.insert(0, str(ROOT))
import demo
import validate_result
from validate_result import validate_case


def test_shipped_manifest():
    demo.verify_files()


@pytest.mark.parametrize('options, conflict', [
    (['--verify-only', '--probe'], ('--verify-only', '--probe')),
    (['--queries', 'Q02', '--all-queries'], ('--queries', '--all-queries')),
])
def test_cli_reports_conflicting_options(monkeypatch, capsys, options, conflict):
    monkeypatch.setattr(sys, 'argv', ['demo.py', *options])
    with pytest.raises(SystemExit) as error:
        demo.main()
    assert error.value.code == 2
    message = capsys.readouterr().err.splitlines()[-1]
    assert all(option in message for option in conflict)


@pytest.mark.parametrize('options, expected, probe', [
    ([], ['Q01'], False),
    (['--queries', 'Q02', 'Q04'], ['Q02', 'Q04'], False),
    (['--all-queries'], demo.QUERY_IDS, False),
    (['--probe'], ['Q01'], True),
])
def test_cli_dispatches_selected_run(monkeypatch, tmp_path, options, expected, probe):
    calls = []
    monkeypatch.setattr(demo, 'run', lambda *args: calls.append(args))
    monkeypatch.setattr(sys, 'argv', ['demo.py', '--output', str(tmp_path / 'output'), *options])
    demo.main()
    assert len(calls) == 1
    assert calls[0][1] == expected
    assert calls[0][-1] is probe


def test_frozen_map_query_binding(tmp_path):
    fixed = demo.prepare_map(tmp_path / 'fixed')
    spec = importlib.util.spec_from_file_location('public_fixed10_binding', fixed / 'fixed10_binding.py')
    binding = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(binding)
    inputs, _, queries = binding.resolve(demo.MAP_ID)
    assert [q['id'] for q in queries['scenarios']] == demo.QUERY_IDS
    image = inputs / 'optemap.pgm'
    with image.open('r+b') as f:
        f.seek(-1, 2)
        byte = f.read(1)
        f.seek(-1, 2)
        f.write(bytes([byte[0] ^ 1]))
    with pytest.raises(ValueError, match='FROZEN_INPUT_CHANGED'):
        binding.resolve(demo.MAP_ID)


def test_modified_shipped_file_is_rejected(tmp_path, monkeypatch):
    (tmp_path / 'x').write_text('changed')
    (tmp_path / 'MANIFEST.json').write_text(json.dumps({'files': {'x': '0' * 64}}))
    monkeypatch.setattr(demo, 'ROOT', tmp_path)
    with pytest.raises(ValueError, match='DEMO_FILE_CHANGED'):
        demo.verify_files()


def fixture_case(tmp_path):
    # Straight, exactly represented cubic B-spline. Negative cases below alter
    # individual evidence channels rather than trusting a summary success flag.
    case = tmp_path / 'Q01_1'
    case.mkdir()
    path = np.array([[0., 0., 0.], [.5, 0., 0.], [1., 0., 0.]])
    np.save(case / 'path.npy', path)
    for name in ['l1_output.json', 'l2_reference_xy.npy', 'l2_soft_target.json', 'l3_scope.npz']:
        (case / name).write_text('fixture layer presence')
    result = dict(success=True, geometry_success=True, exact_endpoint_success=True,
                  tolerant_endpoint_success=False, endpoint_tolerance={'used': False},
                  independent_audit={'valid': True, 'failures': []}, traffic_audit={'valid': True, 'failures': []},
                  constraint_audit={'steering_jump_valid': True}, failure_code='',
                  diagnostics={'costmap_update_acknowledged': True, 'costmap_ack_mismatch_cells': 0,
                               'costmap_ack_hash_mismatch': 0, 'costmap_ack_sequence_mismatch': 0,
                               'costmap_ack_checked_cells': 10},
                  curve_l3={'success': True, 'mode': 'independent', 'certificate': {'max_curvature_bound_1pm': 0.}},
                  metrics={'static_footprint_valid': True, 'kinematic_valid': True,
                           'final_valid_success': True, 'path_length_m': 1.},
                  curve_model={'degree': 3, 'knots': [0., 0., 0., 0., 1., 1., 1., 1.],
                               'coefficients': [[0., 0.], [1/3, 0.], [2/3, 0.], [1., 0.]],
                               'parameters': [0., .5, 1.]})
    (case / 'outcome.json').write_text(json.dumps(result))
    expected = {'start': [0., 0., 0.], 'goal': [1., 0., 0.], 'path_length_m': 1.}
    return case, result, expected


def test_valid_curve_output(tmp_path):
    case, _, expected = fixture_case(tmp_path)
    assert validate_case(case, expected)['curve_output_bound'] is True


@pytest.mark.parametrize('audit', ['independent_audit', 'traffic_audit'])
@pytest.mark.parametrize('fields', [
    {}, {'failures': None}, {'failures': False}, {'failures': {}},
    {'failures': ['blocked segment']},
])
def test_audit_requires_an_explicit_empty_failures_list(tmp_path, audit, fields):
    case, outcome, expected = fixture_case(tmp_path)
    outcome[audit] = {'valid': True, **fields}
    (case / 'outcome.json').write_text(json.dumps(outcome))
    with pytest.raises(ValueError, match=audit):
        validate_case(case, expected)


def sampled_straight_case(tmp_path, parameters, domain=(0., 1.)):
    case, result, expected = fixture_case(tmp_path)
    low, high = domain
    parameters = np.asarray(parameters)
    # Analytic affine curve, including its extrapolation. Keep every other
    # evidence channel consistent so only the parameter contract can reject it.
    path = np.column_stack(((parameters - low) / (high - low),
                            np.zeros(len(parameters)), np.zeros(len(parameters))))
    np.save(case / 'path.npy', path)
    model = result['curve_model']
    model['knots'] = [low] * 4 + [high] * 4
    model['parameters'] = parameters.tolist()
    length = float(np.abs(np.diff(path[:, 0])).sum())
    result['metrics']['path_length_m'] = length
    expected.update(start=path[0].tolist(), goal=path[-1].tolist(), path_length_m=length)
    (case / 'outcome.json').write_text(json.dumps(result))
    return case, expected


@pytest.mark.parametrize('parameters', [
    [-.1, .5, 1.], [0., .5, 1.1],
    [0., .5, .5, 1.], [0., .75, .25, 1.],
])
def test_invalid_curve_parameters_rejected(tmp_path, parameters):
    case, expected = sampled_straight_case(tmp_path, parameters)
    with pytest.raises(ValueError, match='Curve parameters must increase within the spline domain'):
        validate_case(case, expected)


@pytest.mark.parametrize('domain, parameters', [
    ((0., 1.), [0., .1, .9, 1.]),
    ((2., 5.), [2., 2.3, 4.7, 5.]),
    ((2., 5.), [2.3, 3.5, 4.7]),
    ((-3., -1.), [-3., -2., -1.]),
])
def test_ordered_curve_parameters_within_domain_accepted(tmp_path, domain, parameters):
    case, expected = sampled_straight_case(tmp_path, parameters, domain)
    assert validate_case(case, expected)['curve_output_bound'] is True


def piecewise_straight_case(tmp_path, parameters, interior_knots, domain=(0., 1.)):
    case, expected = sampled_straight_case(tmp_path, parameters, domain)
    result = json.loads((case / 'outcome.json').read_text())
    low, high = domain
    knots = [low] * 4 + interior_knots + [high] * 4
    # Greville abscissae exactly represent x=(t-low)/(high-low) with these
    # cubic knots, including repeated knots and translated parameter domains.
    control_x = [(sum(knots[i + 1:i + 4]) / 3 - low) / (high - low)
                 for i in range(len(knots) - 4)]
    result['curve_model'].update(knots=knots, coefficients=[[x, 0.] for x in control_x])
    (case / 'outcome.json').write_text(json.dumps(result))
    return case, expected


@pytest.mark.parametrize('parameters, interior_knots', [
    ([0., .5, 1.], [.4]),
    ([0., .25, 1.], [.25, .75]),
    ([.2, .5, .8], [.1, .4, .9]),
])
def test_curve_samples_cannot_skip_polynomial_boundaries(tmp_path, parameters, interior_knots):
    case, expected = piecewise_straight_case(tmp_path, parameters, interior_knots)
    with pytest.raises(ValueError, match='Curve samples must include internal spline knots'):
        validate_case(case, expected)


@pytest.mark.parametrize('domain, parameters, interior_knots', [
    ((0., 1.), [0., .4, .7, 1.], [.4]),
    ((0., 1.), [0., .4, 1.], [.4, .4]),
    ((0., 1.), [.2, .4, .8], [.1, .4, .9]),
    ((0., 1.), [.4, .6, .8], [.1, .4, .8, .9]),
    ((2., 5.), [2.3, 3.5, 4.7], [2.1, 3.5, 4.9]),
])
def test_curve_samples_cover_polynomial_boundaries(tmp_path, domain, parameters, interior_knots):
    case, expected = piecewise_straight_case(tmp_path, parameters, interior_knots, domain)
    assert validate_case(case, expected)['curve_output_bound'] is True


@pytest.mark.parametrize('control_x, middle_x', [
    ([0., 0., 0., 1.], .125),
    ([0., 1., 0., 1.], .5),
    ([0., 1., 1., 1.], .875),
])
def test_stationary_curve_sample_rejected(tmp_path, control_x, middle_x):
    case, result, expected = fixture_case(tmp_path)
    # x=t^3, x=4(t-.5)^3+.5 and x=1-(1-t)^3 have zero tangents
    # at the start, middle and goal. Their positions and lengths still agree.
    result['curve_model']['coefficients'] = [[x, 0.] for x in control_x]
    np.save(case / 'path.npy', [[0., 0., 0.], [middle_x, 0., 0.], [1., 0., 0.]])
    (case / 'outcome.json').write_text(json.dumps(result))
    with pytest.raises(ValueError, match='Curve samples need finite, nonzero tangents'):
        validate_case(case, expected)


def test_small_nonzero_curve_tangent_accepted(tmp_path):
    # Rescaling the parameter domain preserves the straight path and heading.
    # Squaring this finite derivative would underflow when computing its norm.
    case, expected = sampled_straight_case(tmp_path, [0., 5e199, 1e200], (0., 1e200))
    assert validate_case(case, expected)['curve_output_bound'] is True


@pytest.mark.parametrize('change', ['ack', 'curvature', 'traffic', 'tolerance', 'missing_audit', 'detached_path', 'endpoint'])
def test_invalid_result_never_accepted(tmp_path, change):
    case, result, expected = fixture_case(tmp_path)
    if change == 'ack':
        result['diagnostics']['costmap_ack_hash_mismatch'] = 1
    elif change == 'curvature':
        result['curve_l3']['certificate']['max_curvature_bound_1pm'] = 2.51
    elif change == 'traffic':
        result['traffic_audit']['valid'] = False
    elif change == 'tolerance':
        result['endpoint_tolerance']['used'] = True
    elif change == 'missing_audit':
        del result['independent_audit']
    else:
        path = np.load(case / 'path.npy')
        path[1 if change == 'detached_path' else -1, 1] = .2
        np.save(case / 'path.npy', path)
    (case / 'outcome.json').write_text(json.dumps(result))
    with pytest.raises((ValueError, KeyError)):
        validate_case(case, expected)


def test_mismatched_native_library_rejected(tmp_path, monkeypatch):
    manifest = {'files': {'runtime/v5/install/nav2_snapshot_local/lib/liblayers.so': 'expected'}}
    (tmp_path / 'MANIFEST.json').write_text(json.dumps(manifest))
    (tmp_path / 'loaded_nav2_libraries.json').write_text(json.dumps({
        'snapshot': 'locked', 'processes': [{'libraries': {'/sdk/lib/liblayers.so': 'wrong'}}]}))
    monkeypatch.setattr(validate_result, 'ROOT', tmp_path)
    with pytest.raises(ValueError, match='Loaded native library differs'):
        validate_result.validate_libraries(tmp_path)


@pytest.fixture
def native_snapshot(tmp_path, monkeypatch):
    manifest = {'files': {
        'runtime/v5/install/nav2_snapshot_local/lib/liblayers.so': '1' * 64,
        'runtime/r4/install/nav2_snapshot_local/lib/libnav2_costmap_2d_core.so': '2' * 64,
        'runtime/nav2_sdk/lib/libnav2_smac_planner.so': '3' * 64,
    }}
    (tmp_path / 'MANIFEST.json').write_text(json.dumps(manifest))
    monkeypatch.setattr(validate_result, 'ROOT', tmp_path)
    libraries = {'/sdk/' + Path(name).name: value
                 for name, value in manifest['files'].items()}
    return libraries


@pytest.mark.parametrize('same_process', [False, True])
@pytest.mark.parametrize('mismatched_first', [False, True])
def test_mixed_native_libraries_rejected_in_any_order(
        tmp_path, native_snapshot, same_process, mismatched_first):
    mismatched = {'/other/liblayers.so': '0' * 64}
    groups = [mismatched, native_snapshot] if mismatched_first else [native_snapshot, mismatched]
    if same_process:
        groups = [{name: value for group in groups for name, value in group.items()}]
    snapshot = {'snapshot': 'locked',
                'processes': [{'libraries': group} for group in groups]}
    (tmp_path / 'loaded_nav2_libraries.json').write_text(json.dumps(snapshot))
    with pytest.raises(ValueError, match='Loaded native library differs: liblayers.so'):
        validate_result.validate_libraries(tmp_path)


@pytest.mark.parametrize('same_process', [False, True])
def test_matching_native_library_copies_accepted(tmp_path, native_snapshot, same_process):
    duplicate = {'/other/liblayers.so': native_snapshot['/sdk/liblayers.so']}
    groups = [{**native_snapshot, **duplicate}] if same_process else [native_snapshot, duplicate]
    snapshot = {'snapshot': 'locked',
                'processes': [{'libraries': group} for group in groups]}
    (tmp_path / 'loaded_nav2_libraries.json').write_text(json.dumps(snapshot))
    assert validate_result.validate_libraries(tmp_path) == {
        Path(name).name: value for name, value in native_snapshot.items()}


@pytest.mark.parametrize('missing', ['liblayers.so', 'libnav2_costmap_2d_core.so',
                                   'libnav2_smac_planner.so'])
def test_missing_native_library_rejected(tmp_path, native_snapshot, missing):
    del native_snapshot['/sdk/' + missing]
    snapshot = {'snapshot': 'locked', 'processes': [{'libraries': native_snapshot}]}
    (tmp_path / 'loaded_nav2_libraries.json').write_text(json.dumps(snapshot))
    with pytest.raises(ValueError, match='Loaded native library differs: ' + missing):
        validate_result.validate_libraries(tmp_path)


@pytest.fixture
def result_folder(tmp_path, native_snapshot):
    cases = tmp_path / 'cases'
    cases.mkdir()
    case, _, expected = fixture_case(cases)
    shutil.copytree(case, cases / 'Q02_1')
    (tmp_path / 'expected.json').write_text(json.dumps({
        'version': 'fixture', 'map_id': 'fixture-map',
        'queries': {'Q01': expected, 'Q02': expected}}))
    (tmp_path / 'loaded_nav2_libraries.json').write_text(json.dumps({
        'snapshot': 'locked', 'processes': [{'libraries': native_snapshot}]}))

    def write_run(queries):
        # Self-consistent counts must not allow empty validation or count one
        # physical case twice when the requested IDs themselves are invalid.
        (tmp_path / 'summary.json').write_text(json.dumps({
            'runs': len(queries), 'success': len(queries),
            'exact_endpoint_success': len(queries), 'tolerant_endpoint_success': 0}))
        (tmp_path / 'protocol.json').write_text(json.dumps({
            'version': 'fixture', 'map_id': 'fixture-map',
            'l3_backend': 'independent', 'L1_frozen': True,
            'global_L3_fallback': False, 'moving_window': False,
            'actual_query_order': queries}))
        return tmp_path

    return write_run


@pytest.mark.parametrize('queries', [[], ['Q01', 'Q01'], ['Q99']])
def test_invalid_validation_queries_rejected(result_folder, queries):
    with pytest.raises(ValueError, match='Select nonempty, unique query IDs from expected.json'):
        validate_result.validate(result_folder(queries), queries)


@pytest.mark.parametrize('queries', [['Q01'], ['Q02', 'Q01']])
def test_valid_query_subsets(result_folder, queries):
    result = validate_result.validate(result_folder(queries), queries)
    assert result['passed'] == result['total'] == len(queries)
    assert [case['query'] for case in result['cases']] == queries


@pytest.mark.parametrize('probe', [False, True])
def test_run_checks_environment_before_entrypoint(tmp_path, monkeypatch, probe):
    monkeypatch.setattr(demo, 'verify_files', lambda: {})
    monkeypatch.setattr(demo.platform, 'system', lambda: 'Linux')
    monkeypatch.setattr(demo.platform, 'machine', lambda: 'x86_64')
    monkeypatch.setattr(demo.shutil, 'which', lambda _: '/usr/bin/bwrap')
    monkeypatch.setattr(demo.os, 'sched_getaffinity', lambda _: {0})
    is_file = Path.is_file
    monkeypatch.setattr(Path, 'is_file', lambda p: str(p) == '/opt/ros/humble/setup.bash' or is_file(p))
    monkeypatch.setattr(demo, 'prepare_map', lambda folder: folder)
    monkeypatch.setattr(validate_result, 'validate', lambda *args: {'passed': 1})
    commands = []

    def record_command(args, **kwargs):
        commands.append(args[-1])
        return SimpleNamespace(returncode=0)

    monkeypatch.setattr(demo.subprocess, 'run', record_command)
    venv = tmp_path / 'venv'
    (venv / 'lib/python3.10/site-packages/numpy').mkdir(parents=True)
    demo.run(tmp_path / 'output', ['Q01'], venv, 0, probe=probe)
    entrypoint = 'exec python3 /demo/probe.py' if probe else 'exec python3 ' + demo.R4
    assert commands[0].index('python3 /demo/check_environment.py') < commands[0].index(entrypoint)
