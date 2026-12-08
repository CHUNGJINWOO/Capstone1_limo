"""원자료 보존 diff를 만든다. 새 임시 폴더의 사본에 승인된 2A·2C를 적용한 상태를 기준으로 한다. 후보는 읽기만 한다."""
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

M = Path('/home/USER_NAME/school/2026-2/Capstone1_limo/experiments/d5_p0fix_v1_20261129_M3t7')
SP = Path(sys.argv[1])
S = Path(tempfile.mkdtemp(prefix='step2p-', dir=SP))
base = S / 'base'
shutil.copytree(M / 'tests', base / 'tests', ignore=shutil.ignore_patterns('__pycache__'))
for name in ('step2a_peer_negative_and_name_guard', 'step2c_fleet_recovery_after_restart'):
    subprocess.run(['patch', '-s', '-p1', '-d', str(base), '-i', str(M / 'proposed' / (name + '.patch'))], check=True)
new = S / 'new'
shutil.copytree(base / 'tests', new / 'tests')


def sub(f, old, new_text):
    p = new / f
    s = p.read_text()
    assert s.count(old) == 1, (f, s.count(old), old[:90])
    p.write_text(s.replace(old, new_text))


R = 'tests/vnet/run_vnet.sh'
sub(R, 'echo "LEAK_CHECK=$LEAK rc=$RC" | tee -a "$OUT/runner.log"; exit $RC\n',
    'echo "LEAK_CHECK=$LEAK rc=$RC" | tee -a "$OUT/runner.log"\n'
    '  # 원자료 보존: 시험 프로세스가 모두 끝난 뒤(측정 종료 후) 같은 공용 잠금을 다시 잡고 한다. 보존에 성공해야 임시 폴더를 지운다.\n'
    '  if [ "$RC" != 75 ]; then                                   # 75 = 잠금 때문에 시작하지 않음(보존할 것 없음)\n'
    '    exec 8> "/tmp/d5-testbench-$(id -u).lock"\n'
    '    if flock -w 120 8; then\n'
    '      PA=(); [ "$LEAK" = 1 ] && PA=(--keep)\n'
    '      nice -n 10 python3 -I -B "$HERE/preserve_raw.py" "$OUT" "$REPO/local_data/raw_results/d5_vnet_raw/$(basename "$EXP")" \\\n'
    '        --repo "$REPO" --test-rc "$RC" "${PA[@]}" 2>&1 | tee -a "$OUT/runner.log"; PRC=${PIPESTATUS[0]}\n'
    '    else\n'
    '      echo "RAW_PRESERVE=SKIPPED_LOCK temp directories kept" | tee -a "$OUT/runner.log"; PRC=76\n'
    '    fi\n'
    '    [ "$PRC" != 0 ] && [ "$RC" = 0 ] && RC=76                 # 보존 실패는 조용히 성공으로 끝나지 않는다\n'
    '  fi\n'
    '  exit $RC\n')
sub(R, ' [ -n "$IPC_DIR" ] && rm -rf "$IPC_DIR"; [ -n "${SEC:-}" ] && rm -rf "$SEC"; [ -n "${CLKDIR:-}" ] && rm -rf "$CLKDIR"; }',
    ' :; }   # 임시 폴더는 여기서 지우지 않는다: 바깥 단계가 원자료를 보존한 뒤 지운다(tmp_paths.tsv)\n'
    'record_tmp() { printf \'%s\\t%s\\n\' "$1" "$2" >> "$OUT/tmp_paths.tsv"; }')
sub(R, 'IPC_DIR="$(mktemp -d /tmp/d5ipc-XXXXXX)"; chmod 700 "$IPC_DIR"; IPC="$IPC_DIR/s"\n',
    'IPC_DIR="$(mktemp -d /tmp/d5ipc-XXXXXX)"; chmod 700 "$IPC_DIR"; IPC="$IPC_DIR/s"; record_tmp ipc "$IPC_DIR"\n')
sub(R, 'SEC="$(mktemp -d /tmp/d5sec-XXXXXX)"; chmod 700 "$SEC"\n',
    'SEC="$(mktemp -d /tmp/d5sec-XXXXXX)"; chmod 700 "$SEC"; record_tmp sec "$SEC"\n')
sub(R, 'CLKDIR="$(mktemp -d /tmp/d5clk-XXXXXX)"; chmod 700 "$CLKDIR"\n',
    'CLKDIR="$(mktemp -d /tmp/d5clk-XXXXXX)"; chmod 700 "$CLKDIR"; record_tmp clk "$CLKDIR"\n')
F = 'tests/vnet/fleet_scenario.py'
sub(F, "        self.tmp = Path(tempfile.mkdtemp(prefix='d5fleet-'))\n",
    "        self.tmp = Path(tempfile.mkdtemp(prefix='d5fleet-'))\n"
    "        with open(os.path.join(out, 'tmp_paths.tsv'), 'a') as record:       # 중단돼도 바깥 단계가 DB·저널을 찾는다\n"
    "            record.write('fleet\\t%s\\n' % self.tmp)\n")
sub(F, "        shutil.rmtree(self.tmp, ignore_errors=True)\n",
    "        # 지우지 않는다: 프로세스가 모두 끝난 뒤 실행기가 DB·저널을 보존하고 정리한다.\n")
if 'shutil.' not in (new / F).read_text():
    sub(F, 'import shutil\n', '')
shutil.copy2(SP / 'preserve_raw.py', new / 'tests/vnet/preserve_raw.py')
text = ''
for f in (R, F):
    text += subprocess.run(['diff', '-u', '--label', 'a/' + f, '--label', 'b/' + f, str(base / f), str(new / f)], capture_output=True, text=True).stdout
f = 'tests/vnet/preserve_raw.py'
text += subprocess.run(['diff', '-u', '--label', '/dev/null', '--label', 'b/' + f, '/dev/null', str(new / f)], capture_output=True, text=True).stdout
out = M / 'proposed' / (sys.argv[2] if len(sys.argv) > 2 else 'step2p_raw_evidence.patch')
assert not out.exists()
out.write_text(text)
print('patch lines', len(text.splitlines()))
print('workdir', S)
