# SPDX-License-Identifier: Apache-2.0
"""Compare the fixed ten queries in two extracted public-demo artifacts offline."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
import re
import sys

from result_limits import CURVATURE_ATOL_1PM, MAX_CURVATURE_1PM, PATH_LENGTH_RTOL

ROOT = Path(__file__).resolve().parent
FLAGS = ('exact', 'actual_costmap_ack', 'curve_output_bound')
METRICS = ('path_length_m', 'curvature_bound_1pm')


def read_object(path):
    value = json.loads(path.read_text(encoding='utf-8'))
    if not isinstance(value, dict):
        raise ValueError(f'{path.name}: expected a JSON object')
    return value


def results_dir(folder):
    return folder / 'demo-results' if (folder / 'demo-results').is_dir() else folder


def read_run(folder):
    return (read_object(folder / 'validation.json'), read_object(folder / 'run/protocol.json'),
            read_object(folder / 'run/summary.json'))


def check_run(run, expected, binding, side, problems):
    validation, protocol, summary = run
    ids = set(expected['queries'])
    rows = validation['cases']
    if not isinstance(rows, list):
        raise ValueError(f'{side}: cases must be a list')
    indexed = {}
    counts = Counter()
    for row in rows:
        if not isinstance(row, dict) or not isinstance(row.get('query'), str):
            raise ValueError(f'{side}: case with missing or invalid query ID')
        q = row['query']
        counts[q] += 1
        for field in METRICS:
            value = row.get(field)
            if type(value) not in (int, float) or not math.isfinite(value) or value < 0:
                raise ValueError(f'{side} {q}: invalid {field}')
        digest = row.get('path_file_sha256')
        if not isinstance(digest, str) or not re.fullmatch(r'[a-fA-F0-9]{64}', digest):
            raise ValueError(f'{side} {q}: invalid path_file_sha256')
        for field in FLAGS:
            if type(row.get(field)) is not bool:
                raise ValueError(f'{side} {q}: invalid {field}')
            if not row[field]:
                problems.append(f'{side} {q}：{field} = false')
        if row['curvature_bound_1pm'] > MAX_CURVATURE_1PM + CURVATURE_ATOL_1PM:
            problems.append(f'{side} {q}：曲率上界 {row["curvature_bound_1pm"]:.6f} m⁻¹ 超限')
        if q in ids:
            reference = expected['queries'][q]['path_length_m']
            # validation.json rounds lengths to six decimals after the original acceptance check.
            if abs(row['path_length_m'] - reference) > PATH_LENGTH_RTOL * reference + 0.5e-6:
                problems.append(f'{side} {q}：路径长度超出参考值 1%')
        indexed[q] = row
    for q in sorted(ids | counts.keys()):
        if counts[q] != 1:
            problems.append(f'{side} {q}：出现 {counts[q]} 次，应为 1 次')
            indexed.pop(q, None)
        if q not in ids:
            problems.append(f'{side} {q}：查询不在固定十组中')
    if (protocol['map_id'] != expected['map_id'] or validation['map_id'] != expected['map_id']
            or validation['version'] != protocol['version']):
        raise ValueError(f'{side}: protocol and validation have incompatible map or version')
    for key, filename in [('map_sha256', 'optemap.pgm'), ('queries_sha256', 'queries.json')]:
        if str(protocol.get(key, '')).lower() != binding[filename]:
            raise ValueError(f'{side}: protocol {key} differs from the fixed garage input')
    if Counter(protocol['actual_query_order']) != Counter(expected['queries'].keys()):
        problems.append(f'{side}：protocol.json 的查询清单与固定十组不符')
    for record, keys, target in (
        (validation, ('passed', 'total'), len(ids)),
        (summary, ('runs', 'success', 'exact_endpoint_success'), len(ids)),
        (summary, ('tolerant_endpoint_success',), 0),
    ):
        for key in keys:
            if type(record.get(key)) is not int or record[key] != target:
                problems.append(f'{side}：{key} = {record.get(key)!r}，预期 {target}')
    return indexed


def display_flags(row):
    return '/'.join('✓' if row[key] else '✗' for key in FLAGS)


def compare(before, after, before_label, after_label):
    expected = read_object(ROOT / 'expected.json')
    problems = []
    binding = read_object(ROOT / 'map/binding.json')['input_sha256']
    a = check_run(before, expected, binding, 'A', problems)
    b = check_run(after, expected, binding, 'B', problems)

    changes = 0
    paired = 0
    same_metrics = 0
    table = ['| 查询 | 长度 A → B (m) | Δ 长度 (m) | 曲率上界 A → B (m⁻¹) | Δ 曲率 (m⁻¹) | 精确 / ACK / 曲线绑定 A → B | 路径摘要 |',
             '|---|---:|---:|---:|---:|---|---|']
    digests = ['| 查询 | A · path.npy SHA-256 | B · path.npy SHA-256 |', '|---|---|---|']
    for q in expected['queries']:
        left, right = a.get(q), b.get(q)
        digests.append(f'| {q} | {left["path_file_sha256"] if left else "—"} | {right["path_file_sha256"] if right else "—"} |')
        if left is None or right is None:
            table.append(f'| {q} | — | — | — | — | — | 缺少唯一记录 |')
            continue
        paired += 1
        changed = left['path_file_sha256'].lower() != right['path_file_sha256'].lower()
        changes += changed
        same_metrics += all(left[k] == right[k] for k in METRICS)
        al, ac = (left[k] for k in METRICS)
        bl, bc = (right[k] for k in METRICS)
        table.append(f'| {q} | {al:.6f} → {bl:.6f} | {bl-al:+.6f} | {ac:.6f} → {bc:.6f} | {bc-ac:+.6f} | '
                     f'{display_flags(left)} → {display_flags(right)} | {"变化" if changed else "一致"} |')

    verdict = '需要检查' if problems else '两侧固定十组验收摘要均通过'
    lines = ['# 合成地库 B · 固定十组运行对照', '',
             f'- A：{before_label}', f'- B：{after_label}',
             f'- 结论：**{verdict}**。配对 {paired}/{len(expected["queries"])} 组。'
             f'其中 {same_metrics} 组的长度与曲率摘要均一致，{changes} 组路径文件摘要有变化。',
             f'- 连续曲率上限 {MAX_CURVATURE_1PM:g} m⁻¹，验证器容差 {CURVATURE_ATOL_1PM:g} m⁻¹。Δ 为 B 减 A。',
             '', *table, '']
    if problems:
        lines.extend(['## 检查项', '', *(f'- {item}' for item in problems), ''])
    lines.extend(['## 路径文件核对', '', *digests, '',
                  '长度和曲率取自 validation.json，均保留六位小数。SHA-256 来自验收时的 path.npy 原始文件字节。'
                  '不同摘要表示文件字节有变化；定位几何差异需要两份原始点列。此对照单独记录字节变化。',
                  '', f'地图 SHA-256：`{before[1]["map_sha256"]}`。查询集 SHA-256：`{before[1]["queries_sha256"]}`。', ''])
    return '\n'.join(lines), bool(problems)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('before', type=Path, help='extracted artifact or demo-results directory')
    parser.add_argument('after', type=Path, help='extracted artifact or demo-results directory')
    parser.add_argument('--before-label', default='基线')
    parser.add_argument('--after-label', default='候选')
    parser.add_argument('--compare-paths', action='store_true',
                        help='verify and compare all ten raw path.npy pairs (requires NumPy)')
    parser.add_argument('-o', '--output', type=Path, help='write Markdown (default: stdout)')
    args = parser.parse_args(argv)
    try:
        a, b = results_dir(args.before), results_dir(args.after)
        before, after = read_run(a), read_run(b)
        report, issues = compare(before, after, args.before_label, args.after_label)
        files_a = sum(1 for _ in (a / 'run/cases').glob('*/path.npy'))
        files_b = sum(1 for _ in (b / 'run/cases').glob('*/path.npy'))
        report += f'\n附件中找到的原始路径文件：A {files_a} 份，B {files_b} 份。'
        if not files_a or not files_b:
            report += '逐点几何差异及其原因尚待原始路径核实。'
        report += '\n'
        if args.compare_paths and issues:
            report += '\n请先处理上述验收异常，再核对原始点列。\n'
        elif args.compare_paths:
            from path_evidence import compare_paths
            queries = read_object(ROOT / 'expected.json')['queries']
            report += compare_paths(a, before[0], b, after[0], queries)
        if args.output:
            args.output.write_text(report, encoding='utf-8')
        else:
            sys.stdout.write(report)
        return int(issues)
    except (OSError, ValueError, KeyError, TypeError, OverflowError, ImportError) as error:
        parser.exit(2, f'Cannot compare runs: {error}\n')


if __name__ == '__main__':
    sys.exit(main())
