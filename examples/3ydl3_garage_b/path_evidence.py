# SPDX-License-Identifier: Apache-2.0
"""Compare archived, SHA-256-bound public garage paths in their stored order."""
import hashlib

import numpy as np


def read_path(folder, query, digest):
    file = folder / 'run' / 'cases' / f'{query}_1' / 'path.npy'
    with file.open('rb') as stream:
        if stream.read(6) != b'\x93NUMPY':
            raise ValueError(f'{file}: expected a .npy file')
        stream.seek(0)
        fingerprint = hashlib.sha256()
        for chunk in iter(lambda: stream.read(128 * 1024), b''):
            fingerprint.update(chunk)
    if fingerprint.hexdigest() != digest.lower():
        raise ValueError(f'{file}: SHA-256 differs from validation.json')
    path = np.load(file, allow_pickle=False, mmap_mode='r')
    if (path.ndim != 2 or path.shape[1] != 3 or len(path) < 2
            or path.dtype.kind != 'f' or path.dtype.itemsize not in (4, 8)):
        raise ValueError(f'{file}: expected a real floating-point N × 3 path with N >= 2')
    if not np.isfinite(path).all():
        raise ValueError(f'{file}: non-finite coordinate')
    return path


def compare_paths(a, before, b, after, queries):
    left = {row['query']: row['path_file_sha256'] for row in before['cases']}
    right = {row['query']: row['path_file_sha256'] for row in after['cases']}
    lines = ['', '## 原始点列对照', '',
             '已核对每个文件与本次验收记录的 SHA-256。按原始点序比较 (x, y, yaw)，位置取平面欧氏距离，'
             '航向取最短圆周角。采样数不同时，只报告点数，不做序号配对。', '',
             '| 查询 | 点数 A → B | 原始 (x, y, yaw) 不同的行数 | 最大位置差 (m) | 最大航向差 (rad) |',
             '|---|---:|---:|---:|---:|']
    comparable = total_points = changed_points = 0
    for query in queries:
        p = read_path(a, query, left[query])
        q = read_path(b, query, right[query])
        if len(p) != len(q):
            lines.append(f'| {query} | {len(p)} → {len(q)} | 采样数不同 | — | — |')
            continue
        differing = int(np.any(p != q, axis=1).sum())
        comparable += 1
        total_points += len(p)
        changed_points += differing
        with np.errstate(invalid='ignore', over='ignore'):
            delta = np.subtract(p, q, dtype=np.float64)
            distance = float(np.hypot(delta[:, 0], delta[:, 1]).max())
            yaw = delta[:, 2]
            angle = float(np.max(np.abs(np.arctan2(np.sin(yaw), np.cos(yaw)))))
        if not (np.isfinite(distance) and np.isfinite(angle)):
            raise ValueError(f'{query}: coordinate difference exceeds float64 range')
        lines.append(f'| {query} | {len(p)} → {len(q)} | {differing} | {distance:.9g} | {angle:.9g} |')
    lines.extend(['', f'{comparable}/{len(queries)} 条路径采样数相同，共 {total_points:,} 对采样点，'
                      f'其中 {changed_points:,} 对的原始坐标或朝向数值有变化。'])
    return '\n'.join(lines) + '\n'
