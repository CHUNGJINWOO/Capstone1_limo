"""Regression tests for publish_check with synthetic material only. Run: python3 test_publish_check.py

Fixtures are assembled at run time so that this source file does not itself look like a record.
"""
import contextlib
import io
import json
import subprocess
import tempfile
import unittest
from pathlib import Path

import publish_check as pc

SESSION = {'session' + '_id': 'synthetic-0001', 'agent' + '_id': 'fixture-agent', 'work' + 'tree': '/tmp/x', 'branch': 'b',
           'note': 'synthetic record for the publication check tests'}
TASK = {'task' + '_id': 'fixture-task', 'scope' + '_paths': ['experiments/x'], 'title': 'synthetic ownership record'}
SECRET_MAP = ''.join(f'room {i} corridor {i * 7} door {i * 13} wall segment {i * 3}\n' for i in range(120))
HARNESS_ID = 'claude-99-' + '20990101T000000-' + 'abc123'
HOST = 'fixture-hostname'


class Repo:
    def __init__(self, root):
        self.root = Path(root)
        for args in (['init', '-q', '-b', 'main'], ['config', 'user.email', 't@users.noreply.github.com'], ['config', 'user.name', 't']):
            self.git(*args)
        self.commit({'README.md': 'base\n'})
        self.git('tag', 'base')

    def git(self, *args):
        return subprocess.run(['git', '-C', str(self.root), *args], capture_output=True, text=True, check=True).stdout

    def commit(self, files, remove=()):
        for name, body in files.items():
            path = self.root / name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(body if isinstance(body, bytes) else body.encode())
        for name in remove:
            self.git('rm', '-q', name)
        self.git('add', '-A')
        self.git('commit', '-q', '-m', 'step')


class PublishCheck(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory(prefix='publish_check_')
        self.addCleanup(folder.cleanup)
        self.repo = Repo(folder.name)
        self.checker = pc.Checker(restricted=[('restricted/site_map.txt', SECRET_MAP.encode())], terms=[HOST])

    def verdicts(self):
        return {path: verdict for verdict, _, path, _, _ in pc.run(str(self.repo.root), 'base', 'HEAD', self.checker)}

    def assert_all(self, expected):
        got = self.verdicts()
        self.assertEqual({k: got.get(k) for k in expected}, expected)

    def test_top_level_record(self):
        self.repo.commit({'notes.json': json.dumps(SESSION), 'ledger.yaml': ''.join(f'{k}: {v}\n' for k, v in TASK.items())})
        self.assert_all({'notes.json': 'BLOCK', 'ledger.yaml': 'BLOCK'})

    def test_deeply_nested_record(self):
        deep = 'experiments/run/harness/posthoc_20990101T000000/more/levels'
        self.repo.commit({f'{deep}/session-start.json': '{}', f'{deep}/release.json': '{}', f'{deep}/attach-x.json': '{}',
                          'a/b/c/d/e/f/plain_name.json': json.dumps(SESSION)})
        self.assert_all({f'{deep}/session-start.json': 'BLOCK', f'{deep}/release.json': 'BLOCK', f'{deep}/attach-x.json': 'BLOCK',
                         'a/b/c/d/e/f/plain_name.json': 'BLOCK'})

    def test_renamed_record(self):
        self.repo.commit({'results/metrics.dat.txt': json.dumps(TASK), 'docs/summary.md': SECRET_MAP})
        self.assert_all({'results/metrics.dat.txt': 'BLOCK', 'docs/summary.md': 'BLOCK'})

    def test_partially_modified_restricted_material(self):
        lines = SECRET_MAP.splitlines(True)
        changed = ''.join(lines[:100]) + 'an extra paragraph that was not in the original at all\n' * 3
        self.repo.commit({'data/other.csv': changed})
        self.assert_all({'data/other.csv': 'BLOCK'})

    def test_material_only_in_a_past_commit(self):
        self.repo.commit({'tmp/leftover.json': json.dumps(SESSION), 'keep.py': 'print(1)\n'})
        self.repo.commit({}, remove=['tmp/leftover.json'])
        self.assertFalse((self.repo.root / 'tmp/leftover.json').exists())
        self.assert_all({'tmp/leftover.json': 'BLOCK', 'keep.py': 'ALLOW'})

    def test_normal_source_is_kept(self):
        harness_code = 'def open_session(session_id, agent_id, worktree):\n    return {"session_id": session_id, "agent_id": agent_id}\n'
        self.repo.commit({'scripts/agent_harness/harness.py': harness_code,
                          'experiments/x/harness/gate/run_gate.py': 'print("safety harness")\n',
                          'experiments/x/harness/RESULTS.md': '# Gate harness results\nPASS 3/3\n',
                          'fleet_control/server/http_api.py': 'LEASE = {"lease_epoch": 1}\n',
                          'docs/design/NAV_PROPOSAL.md': '# Navigation proposal\n', 'src/CMakeLists.txt': 'project(x)\n'})
        got = self.verdicts()
        self.assertEqual(set(got.values()), {'ALLOW'}, got)

    def test_patches_are_judged_by_their_targets(self):
        body = ''.join(f'+    "{k}": 1,\n' for k in SESSION)
        self.repo.commit({'patches/server.patch': f'--- a/x/service.py\n+++ b/x/service.py\n@@ -1 +1 @@\n{body}',
                          'patches/ledger.patch': f'--- a/x/ledger.json\n+++ b/x/ledger.json\n@@ -1 +1 @@\n{body}'})
        self.assert_all({'patches/server.patch': 'ALLOW', 'patches/ledger.patch': 'BLOCK'})

    def test_agent_ownership_tables_are_held(self):
        owner = '담' + '당'
        agents = f'# 남은 항목\n\n| 항목 | {owner} |\n|---|---|\n| a | Claude-98 |\n| b | Codex |\n'
        parts = f'# 설계\n\n| 기능 | {owner} |\n|---|---|\n| 정지 | Safety Gate |\n| 경로 | Nav2 |\n'
        self.repo.commit({'x/integ/plan.md': agents, 'x/integ/design.md': parts, 'x/y/OPEN_' + 'ITEMS_1.md': '# list\n'})
        self.assert_all({'x/integ/plan.md': 'HOLD', 'x/integ/design.md': 'ALLOW', 'x/y/OPEN_' + 'ITEMS_1.md': 'BLOCK'})

    def test_security_audit_output(self):
        title = '인증 정보 ' + '노출'
        self.repo.commit({'x/analysis/secret_scan_final.json': '{"files": 1}', 'x/docs/report.md': f'# Report\n\n## 8. {title}\ndetails\n',
                          'x/tools/secret_scan.py': 'print("scanner")\n'})
        self.assert_all({'x/analysis/secret_scan_final.json': 'BLOCK', 'x/docs/report.md': 'REDACT', 'x/tools/secret_scan.py': 'ALLOW'})

    def test_synthetic_test_data_is_kept(self):
        journal = {'agent': ['robot'], 'lease_epoch': 3, 'mission': 'm1', 'state': 'IDLE'}
        self.repo.commit({'experiments/sim/agent_journal_final.json': json.dumps(journal),
                          'experiments/sim/result.json': json.dumps({'session': 'map-1', 'pass': True}),
                          'experiments/sim/profile.json': json.dumps({'agent_id': 'fixture-agent', 'profile': '/PATH'})})
        got = self.verdicts()
        self.assertEqual(set(got.values()), {'ALLOW'}, got)

    def test_identifiers_and_private_terms_need_masking(self):
        self.repo.commit({'docs/report.md': f'# Report\nrun by {HARNESS_ID}\n', 'out/env.json': json.dumps({'host': HOST})})
        self.assert_all({'docs/report.md': 'REDACT', 'out/env.json': 'REDACT'})

    def test_unlisted_types_are_held_until_reviewed(self):
        pgm = b'P5\n2 2\n255\n\0\0\0\0'
        self.repo.commit({'maps/site.pgm': pgm, 'tool.unknownext': 'x\n'})
        self.assert_all({'maps/site.pgm': 'HOLD', 'tool.unknownext': 'HOLD'})
        sha = self.repo.git('rev-parse', 'HEAD:maps/site.pgm').strip()
        self.checker.reviewed.add(sha)
        self.assert_all({'maps/site.pgm': 'ALLOW', 'tool.unknownext': 'HOLD'})

    def test_exit_status(self):
        self.repo.commit({'ok.py': 'print(1)\n'})
        quiet = io.StringIO()
        with contextlib.redirect_stdout(quiet):
            self.assertEqual(pc.main(['--repo', str(self.repo.root), '--base', 'base']), 0)
            self.repo.commit({'n.json': json.dumps(SESSION)})
            self.assertEqual(pc.main(['--repo', str(self.repo.root), '--base', 'base']), 1)

    # Statements inside technical documents. Fixtures are split so that this file does not match the rules itself.
    def doc(self, *lines):
        return '# Field note\n\nControlled-area test, 0.14 m/s.\n' + ''.join(line + '\n' for line in lines)

    def test_unquoted_user_speech(self):
        who = '사' + '용자'
        self.repo.commit({
            'a/README.md': self.doc(who + ': 그 모드는 못 쓰겠으니 어제 설정으로 돌리고 왕복만 고쳐.'),
            'a/b.md': self.doc('- ' + who + ' 답: 그대로 진행해.'),
            'a/c.md': self.doc('## 21:40 통합 승인 (' + who + ' 채팅)'),
            'a/d.md': self.doc('- 14:22 ' + who + ': 녹화는 계속 켜 둬.'),
        })
        self.assert_all({p: 'REDACT' for p in ('a/README.md', 'a/b.md', 'a/c.md', 'a/d.md')})

    def test_time_stamped_user_speech(self):
        who = '사' + '용자'
        self.repo.commit({
            'v.md': self.doc('- 17:48 ' + who + ' "끄고 회수": 카메라와 기록을 정지.'),
            'w.md': self.doc('- 12-01 23:15 ' + who + ' 보고: 변환기 접촉 불량.'),
            'x.md': self.doc('- ' + who + ' 지시: 녹화를 먼저 켠다.'),
            'y.md': self.doc('이후 ' + who + ' "그대로 가": 설정 유지.'),
            'ui.md': self.doc('- 17:48 순회 정지. ' + who + '가 "정지" 버튼을 누를 수 있다.', '- ' + who + ' 승인: 필요(미승인).'),
        })
        self.assert_all({'v.md': 'REDACT', 'w.md': 'REDACT', 'x.md': 'REDACT', 'y.md': 'REDACT', 'ui.md': 'ALLOW'})

    def test_registry_session_lease_audit_prose(self):
        self.repo.commit({
            'freeze.md': self.doc('감사 결과 유효 Lea' + 'se 0건, Regi' + 'stry 현재 세션 12건, 종료 세션 1건이었다.'),
            'state.md': self.doc('종료 세션을 가진 작업도 작업 상' + '태는 proposed였다.'),
            'design.md': self.doc('- Registry는 세션과 Lease를 기록한다. Lease 만료는 프로세스 권한을 취소하지 않는다.',
                                  '- 제어권 Lease 획득·만료·반환을 시험했고 8/8 통과.', '- 작업 상태는 EXECUTING, CANCELED 중 하나다.'),
        })
        self.assert_all({'freeze.md': 'REDACT', 'state.md': 'REDACT', 'design.md': 'ALLOW'})

    def test_ledger_entry_inside_a_technical_document(self):
        task = '`d99b-' + 'fixture-select`'
        self.repo.commit({
            'VALIDATION.md': self.doc('- 12-04 Har' + 'ness ' + task + ': veri' + 'fy VERIFIED 3/3, post' + 'flight BLOCKED(범위 밖 9건)'),
            'report.md': self.doc('- Ta' + 'sk ' + task + ', Lea' + 'se epoch 1.'),
            'closing.txt': self.doc('veri' + 'fy: **NOT_' + 'VERIFIED**'),
            'x/proposed/common_docs_20990101.patch': '+++ b/HANDOFF.md\n+one line\n',
        })
        self.assert_all({'VALIDATION.md': 'REDACT', 'report.md': 'REDACT', 'closing.txt': 'REDACT',
                         'x/proposed/common_docs_20990101.patch': 'BLOCK'})

    def test_agent_assignment_and_wait_instruction(self):
        self.repo.commit({
            'plan.md': self.doc('- **Claude-' + '05:** 재현을 확인하고 개선안 검토.'),
            'order.md': self.doc('- 독립 검토은 Claude-' + '06, 완료 뒤 대기.'),
            'hand.md': self.doc('- Co' + 'dex 담당. 다른 담당은 구현하지 않는다.'),
        })
        self.assert_all({p: 'HOLD' for p in ('plan.md', 'order.md', 'hand.md')})

    def test_credential_exposure_finding_inside_a_report(self):
        self.repo.commit({
            'a.md': self.doc('| 실제 ' + '값 | 14개, 빌드 산출물 **164개 파일** |'),
            'b.md': self.doc('- 빌드 로' + '그에 셸 환경 전체(메시징 토큰)가 남았다.'),
            'c.md': self.doc('| 시험 차단 조건, 인증 ' + '값 파일 164개 | 조치 필요 |'),
            'rule.md': self.doc('- 시계 키·인증 값은 파일 경로(0600)로만. 환경 변수·로그·API에 넣지 않는다.',
                                '- 토큰 파일은 본인만 열고 채팅·QR·저장소에 넣지 않는다.'),
        })
        self.assert_all({'a.md': 'REDACT', 'b.md': 'REDACT', 'c.md': 'REDACT', 'rule.md': 'ALLOW'})

    def test_safety_constraint_documents_stay_allowed(self):
        self.repo.commit({
            'safety.md': self.doc(
                '- 실차 접속·배포·주행은 각각 별도 승인이 필요하다. 지금은 미승인.',
                '- H6 NOT_VERIFIED, 실차 모터 구동 BLOCKED. 사용자 결정 필요.',
                '- 래치면 사유를 적고 사용자에게 알린다. 에이전트가 임의로 reset 하지 않는다.',
                '3. 사용자: 충전선을 분리한 상태에서 전원을 켠다.',
                '- Lease 반환 뒤 118 ms 안에 정지. 제어권 Lease 획득·만료 확인.',
                '- 12-05 사용자 결정: 후진은 무인 운영에서 비활성.'),
            'harness_design.md': self.doc(
                '| 경고 | 범위 충돌, Postflight BLOCKED, 정책 거부 |',
                '- 하네스 verify VERIFIED와 독립 검토를 모두 요구한다.'),
            'results.md': self.doc('- Claude-06 재확인 PASS (단위 53/53).'),
            'voice.md': self.doc('사용자 발화·버튼 입력을 목적지 선택으로 바꾼다.'),
            'tool.py': '# 사' + '용자: this is source code, not a record\n',
        })
        self.assert_all({p: 'ALLOW' for p in ('safety.md', 'harness_design.md', 'results.md', 'voice.md', 'tool.py')})

    def test_reviewed_blob_keeps_a_technical_ownership_note(self):
        body = self.doc('Agent 경로는 Co' + 'dex 담당 파일이며 수정하지 않았다.')
        self.repo.commit({'contract.md': body})
        self.assert_all({'contract.md': 'HOLD'})
        self.checker.reviewed.add(self.repo.git('rev-parse', 'HEAD:contract.md').strip())
        self.assert_all({'contract.md': 'ALLOW'})


if __name__ == '__main__':
    unittest.main()
