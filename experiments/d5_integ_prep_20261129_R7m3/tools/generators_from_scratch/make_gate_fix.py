"""Central Gate의 하트비트 나이 유효성 수정 diff를 만든다(원본은 읽기만). 인자: <f4 폴더> <패치 출력 파일>"""
import difflib
import sys
from pathlib import Path

base, out = Path(sys.argv[1]), Path(sys.argv[2])
rel = 'candidate/gate/goal_gate_node.py'
old = (base / rel).read_text()
a = "            edge = {'link': e.get('link_connected') is True and hb_age is not None and hb_age < 0.5,\n"
b = ("            # 하트비트 나이는 숫자이고 0 이상 0.5 s 미만일 때만 연결(Agent 보고와 같은 계약). 음수·NaN·±Infinity·문자열·불리언·없음은 끊김.\n"
     "            edge = {'link': e.get('link_connected') is True and type(hb_age) in (int, float) and 0 <= hb_age < 0.5,\n")
assert old.count(a) == 1
new = old.replace(a, b)
with open(out, 'x') as f:
    f.write(''.join(difflib.unified_diff(old.splitlines(True), new.splitlines(True), 'a/' + rel, 'b/' + rel)))
print('ok')
