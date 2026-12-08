"""[D18] 화면에서 시작하는 한 흐름: SAVE 버튼 → 실제 Agent·게이트 저장·등록 → 층 목록 → 통합본(합성) 업로드 → 목적지 → 방문객 페이지.

실제: Fleet 서버 + 분산 Robot Agent + 목표 게이트 + slam_toolbox + map_saver_cli + Map Registry + headless Chrome(sandbox 켬).
모의·기록·합성: Mock 로봇 + 기록 LiDAR bag, 통합본은 저장 격자에 점유 칸을 더한 합성 지도. 실차 아님. arm 하지 않는다.

학습 주석: 브라우저는 서버와 같은 network namespace(lo)에서 돌아야 하므로 이 드라이버가 띄운다. 새 mount namespace에서 개인 브라우저·키
폴더를 가리고 임시 HOME을 tmpfs에 둔 뒤, 중첩 user namespace에서 root가 아닌 uid로 권한을 모두 버리고 실행한다(sandbox를 끄지 않는다).
"""
import json
import os
import pwd
import shutil
import subprocess
import tempfile
import time
from pathlib import Path

import fleet_scenario as fs
from vsave_scenario import Fleet, maps_of

HERE = Path(__file__).resolve().parent
# 방문객 지도 정책: published(관리자가 게시한 미검증 지도 표시) | verified(서버 기본: 미검증 지도는 숨김)
POLICY = os.environ.get('D5_VSAVE_POLICY', 'published')
STEPS = 13 if POLICY == 'published' else 12


class UiFleet(Fleet):
    def start_server(self, gate=True):
        cmd = ['python3', '-s', '-m', 'fleet_server', 'serve', '--data-dir', str(self.tmp / 'data'), '--bind', '127.0.0.1',
               '--port', str(fs.PORT), '--visitor-port', str(fs.VPORT), '--central-goal-gate']
        if POLICY == 'published':
            cmd += ['--visitor-map-policy', 'published']          # verified는 옵션을 주지 않아 서버 기본값을 확인한다
        self.server = self.spawn('server', cmd)
        end = time.time() + 15
        while time.time() < end:
            if self.api('GET', '/health', None)[0] == 200:
                return True
            time.sleep(0.2)
        return False
REAL_HOME = pwd.getpwnam('USER_NAME').pw_dir
NODE = REAL_HOME + '/.nvm/versions/node/v22.23.5/bin/node'
PLAYWRIGHT = REAL_HOME + '/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/node_modules/playwright-core'
PROBE = HERE.parents[3] / 'd5_web_v3_20261129_V9t4/tools/sandbox_probe.cjs'
WRAP = r'''set -eu
B="$1"; shift
mount -t tmpfs tmpfs "$B"; mkdir "$B/home" "$B/tmp"
for d in "$REAL_HOME/.config/google-chrome" "$REAL_HOME/.config/chromium" "$REAL_HOME/.pki" "$REAL_HOME/.ssh" "$REAL_HOME/.local/share/keyrings" /run/user/*; do
  if [ -d "$d" ]; then mount -t tmpfs tmpfs "$d"; fi
done
exec unshare --user --map-user=1000 --map-group=1000 setpriv --inh-caps=-all --ambient-caps=-all \
  env -i HOME="$B/home" TMPDIR="$B/tmp" PATH="$(dirname "$NODE"):/usr/bin:/bin" LANG=C.UTF-8 PLAYWRIGHT_DIR="$PLAYWRIGHT_DIR" READY_JSON="${READY_JSON:-}" "$NODE" "$@"
'''


def browser_process(out, name, env_extra, script_args):
    # Chrome의 임시 소켓 경로는 108자를 넘을 수 없다: tmpfs를 붙일 자리는 짧은 새 폴더로 한다(빈 폴더는 지우지 않는다).
    base = Path(tempfile.mkdtemp(prefix='d18-', dir='/tmp'))
    env = dict(os.environ, REAL_HOME=REAL_HOME, NODE=NODE, PLAYWRIGHT_DIR=PLAYWRIGHT, **env_extra)
    log = open(os.path.join(out, name + '.log'), 'w')
    return subprocess.Popen(['unshare', '--mount', '--propagation', 'private', 'bash', '-c', WRAP, 'wrap', str(base)] + script_args,
                            env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)


def wait_process(d, proc, limit):
    end = time.time() + limit
    while proc.poll() is None and time.time() < end:
        d.spin(0.25)                         # 브라우저를 기다리는 동안에도 모의 로봇 상태를 계속 관측한다
    if proc.poll() is None:
        os.killpg(proc.pid, 9)
        return 'TIMEOUT'
    return proc.returncode


def run(d, out):
    if not d.check('known_visitor_policy', POLICY in ('published', 'verified'), POLICY):
        return
    f = UiFleet(d, out)
    try:
        if not (d.ready() and fs.processes_running(d, f)):
            return
        view = f.wait(lambda: (lambda r: r if r.get('distributed', {}) and r['distributed'].get('central') == 'ONLINE'
                               and r['distributed'].get('edge') == 'ONLINE' else None)(f.robot()), 40)
        if not d.check('fleet_distributed_view_online', bool(view), view and view['distributed'].get('block_reasons')):
            return
        t0 = time.time()
        made = [f.api('POST', f'/map-registry/{kind}', 'admin', body) for kind, body in (
            ('facilities', {'facility_id': 'fac', 'name': 'Test Campus'}),
            ('buildings', {'building_id': 'bld', 'facility_id': 'fac', 'name': 'Test Hall'}),
            ('floors', {'floor_id': 'fl1', 'building_id': 'bld', 'level_name': 'L1'}))]
        if not d.check('building_and_floor_registered_by_api', all(st in (200, 201) for st, _ in made), made):
            return
        st, link = f.api('POST', '/visitor-links', 'admin', {'label': 'vsaveui', 'ttl_s': 600})
        if not d.check('visitor_link_issued', st in (200, 201) and bool(link.get('path')), st):
            return
        gate_ok = f.wait(lambda: (d.gate or {}).get('state') == 'IDLE' and (d.gate or {}).get('mapping') in ('IDLE', 'STOPPED', 'PAUSED'), 20)
        d.check('gate_ready_for_save', bool(gate_ok), {k: (d.gate or {}).get(k) for k in ('state', 'mapping')})
        shutil.copyfile(PROBE, os.path.join(out, 'sandbox_probe.cjs'))
        rc = wait_process(d, browser_process(out, 'probe', {}, [os.path.join(out, 'sandbox_probe.cjs')]), 40)
        if not d.check('browser_sandbox_available', rc == 0, rc):
            return                                     # sandbox가 안 되면 우회하지 않고 멈춘다
        ready = {'url': f'http://127.0.0.1:{fs.PORT}', 'visitor_url': f'http://127.0.0.1:{fs.VPORT}' + link['path'],
                 'admin_token_file': str(f.tmp / 'secrets/admin.token'), 'building_id': 'bld', 'floor_id': 'fl1', 'policy': POLICY}
        rc = wait_process(d, browser_process(out, 'ui_flow', {'READY_JSON': json.dumps(ready)},
                                             [str(HERE / 'vsave_ui_flow.cjs'), os.path.join(out, 'screens')]), 200)
        lines = Path(out, 'ui_flow.log').read_text(errors='replace').splitlines()
        steps = [x for x in lines if x[:2].isdigit()]
        d.check('browser_flow_all_steps_pass', rc == 0 and len(steps) == STEPS and all('| PASS' in x for x in steps),
                {'rc': rc, 'lines': [x[:300] for x in lines if '| PASS' not in x][:14]})
        st, maps = maps_of(f, 'fl1')
        derived = [m for m in maps if (m.get('verification_evidence') or {}).get('derivation')]
        original = [m for m in maps if m not in derived]
        d.check('registry_has_saved_original_and_merged', len(original) == 1 and len(derived) == 1
                and original[0].get('source_mode') == 'SLAM_SAVED_BUNDLE'
                and derived[0]['verification_evidence']['derivation']['source_map_version_id'] == original[0]['map_version_id']
                and all(m.get('verification_status') == 'UNVERIFIED' for m in maps), [(m.get('label'), m.get('source_mode')) for m in maps])
        st, dests = f.api('GET', '/guide/destinations', 'admin')
        rows = dests.get('destinations', [])
        d.check('destinations_bound_to_saved_original', len(rows) == 2 and original
                and all(r.get('map_version_id') == original[0]['map_version_id'] for r in rows), [r.get('map_version_id') for r in rows])
        st, missions = f.api('GET', '/missions', 'admin')
        items = missions.get('missions') if isinstance(missions, dict) else missions
        d.check('no_mission_created', st == 200 and items == [], str(missions)[:200])
        d.check('server_and_agent_still_running', f.server.poll() is None and f.agent.poll() is None, [f.server.poll(), f.agent.poll()])
        d.check('no_wheel_motion_during_whole_scenario', not d.nonzero(since=t0), len(d.nonzero(since=t0)))
    finally:
        f.close()
