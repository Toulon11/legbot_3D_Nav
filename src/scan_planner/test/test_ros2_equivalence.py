#!/usr/bin/python3
"""Pinned develop 332c68b algorithms, with explicit task-only transport exceptions.
No git checkout or mutable branch pointer is used at test time.
"""
import hashlib,json
from pathlib import Path
root=Path(__file__).resolve().parents[1]
b=json.loads((root/'test/ros2_algorithm_baseline.json').read_text())
assert b['baseline']=='332c68bb68571aa5c705c9e1b41c8bac2b38cca3'
for path,entry in b['files'].items():
    lines=(root/path).read_text().splitlines(keepends=True)
    for patch in reversed(entry['task_only_exceptions']):
        assert lines[patch['start']:patch['end']]==patch['task_lines'],path
        lines[patch['start']:patch['end']]=patch['baseline_lines']
    assert hashlib.sha256(''.join(lines).encode()).hexdigest()==entry['sha256'],path
print('PASS pinned 332c68b source audit: %d original algorithm files; only recorded task transport/recovery hooks differ'%len(b['files']))
