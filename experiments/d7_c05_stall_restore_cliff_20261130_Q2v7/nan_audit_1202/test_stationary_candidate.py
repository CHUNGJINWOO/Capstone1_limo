#!/usr/bin/env python3
"""정지 점검 후보: 결함 기록은 모두 불통과, 정상 정지 기록은 통과, 실제 움직임은 불통과(Hypothesis, database=None)."""
import json, sys, tempfile, os
from pathlib import Path
sys.argv = [sys.argv[0], '../viscol_gz_20261201', os.path.join(os.environ['D5_TEST_TMP'], 'unused_%d.json' % os.getpid())]
import nan_audit as A  # noqa: E402  (감사를 한 번 다시 돌리고 같은 속성을 후보에 적용)
from hypothesis import strategies as st
ns = A.driver_functions_all((Path('candidate/driver_gz.py')).read_text())
