#!/usr/bin/env python3
"""Git 백업 묶음(.bundle) 안의 객체에서 감사 대상 값을 찾는다. 값은 메모리에만 두고 개수만 출력한다.

audit_secrets.py 결과의 파일 목록에서 값을 다시 읽어, 임시 폴더에 푼 묶음의 모든 객체와 대조한다. 원본은 읽기만 한다.
사용: python3 -I -B audit_bundle.py <audit_result.json> <secret_scan.py 폴더> <묶음> <새 임시 폴더>
"""
import importlib.util
import json
import os
import subprocess
import sys

audit, scan_dir, bundle, work = sys.argv[1:5]
spec = importlib.util.spec_from_file_location('secret_scan', os.path.join(scan_dir, 'secret_scan.py'))
base = importlib.util.module_from_spec(spec); spec.loader.exec_module(base)
needles = {}
for label, info in json.load(open(audit))['values'].items():
    if info['verdict'] != 'REAL_RUNTIME_RECORD':
        continue
    for path in info['files']:
        text = open(path, 'rb').read().decode('utf-8', 'replace')
        for form in base.FORMS:
            for m in form.finditer(text):
                value = m.group(2).strip('\'" ;,')
                if m.group(1) in info['names'] and len(value) == info['length']:
                    needles.setdefault(label, value.encode())
        if label in needles:
            break
repo = os.path.join(work, 'bundle.git')
subprocess.run(['git', 'clone', '--quiet', '--mirror', bundle, repo], check=True, capture_output=True)
proc = subprocess.Popen(['git', '-C', repo, 'cat-file', '--batch-all-objects', '--batch'], stdout=subprocess.PIPE)
objects, matched = 0, []
while True:
    head = proc.stdout.readline()
    if not head:
        break
    oid, otype, size = head.split()
    body = proc.stdout.read(int(size)); proc.stdout.read(1)
    objects += 1
    found = sorted(label for label, value in needles.items() if value in body)
    if found:
        matched.append((oid.decode(), otype.decode(), found))
print('values loaded', len(needles), '| objects', objects, '| matched objects', len(matched))
for item in matched:
    print('  ', item)
