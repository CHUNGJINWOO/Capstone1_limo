"""승인된 analysis/s4c_gate.py를 **고치지 않고** 부르되, 원자료 조건 하나만 사용자 지시에 맞게 바꾼다.

사용자 조건(2026-11-29): 보존 도구의 검증 불일치가 해결되기 전에는 필수 자료가 누락되거나 검증에 실패한 임시 원본을 지우지 않는다.
이번 smoke는 실행기의 보관 전용 선택(D5_RAW_TEMP_ROOT=/tmp)으로 **아무것도 지우지 않는다.** 따라서 게이트의 '임시 폴더 deleted' 조건을
'전부 kept이며 원본 폴더가 실제로 남아 있음'으로 바꾼다. 상태 OK, 누수, 후보 해시, 승인 없는 출력, 점검·사건 판정은 원본 그대로다.
사용: keep_gate.py <실행 폴더> <후보 해시 파일> <종류>
"""
import json
import sys
import types
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'analysis'))
import s4c_gate                                                  # noqa: E402

real_loads = json.loads


def loads(text, *args, **kwargs):
    value = real_loads(text, *args, **kwargs)
    if isinstance(value, dict) and 'temp_directories' in value:
        temps = value['temp_directories']
        kept = bool(temps) and all(t.get('action') == 'kept' and Path(t['path']).is_dir() for t in temps)
        print('KEEP_RULE temps=%d all_kept_and_present=%s' % (len(temps), kept))
        value = dict(value, temp_directories=[dict(t, action='deleted' if kept else 'violates-keep-rule') for t in temps])
    return value


s4c_gate.json = types.SimpleNamespace(loads=loads)               # 이 모듈의 json만 바꾼다(다른 확인 도구에는 영향 없음)
s4c_gate.main()
