"""[D8] 분산 Agent 변경(한 번만 적용): 운영 요청 결과의 오귀속 제거, 층을 지정한 SAVE의 Registry 등록."""
import sys
from pathlib import Path

p = Path(sys.argv[1]) / 'agent/limo_robot_agent/limo_robot_agent/distributed_adapter.py'
text = p.read_text()


def sub(old, new):
    global text
    assert text.count(old) == 1, (text.count(old), old[:80])
    text = text.replace(old, new)


sub("""MAPPING_DONE = {'mapping_start': 'RUNNING', 'mapping_resume': 'RUNNING', 'mapping_pause': 'PAUSED', 'mapping_stop': 'STOPPED'}
""", """MAPPING_DONE = {'mapping_start': 'RUNNING', 'mapping_resume': 'RUNNING', 'mapping_pause': 'PAUSED', 'mapping_stop': 'STOPPED'}
OP_TIMEOUT_S = 25.0
SAVE_UPLOAD_TIMEOUT_S = 20.0        # 게이트 저장 확인 뒤 등록에 쓰는 시간(서버 화면의 대기 40 s 안)
SAVE_FILE_LIMIT = 40 * 1024 * 1024


def op_rejection(item, ev):
    \"\"\"[D8] 게이트 사건이 **이 운영 요청**의 거부·실패면 사유 코드, 아니면 None.

    앞의 구현은 종류만 보아, 다른 요청의 거부(예: RESUME 거부)가 대기 중인 PAUSE·STOP을 실패로 만들 수 있었다.\"\"\"
    op, kind = item['op'], ev.get('type')
    if op.startswith('mapping_'):
        mine = kind == 'mapping_rejected' and ev.get('op') == op.split('_', 1)[1]
    elif op in ('arm', 'confirm_localization', 'save'):
        mine = kind == {'arm': 'arm_rejected', 'confirm_localization': 'localization_rejected', 'save': 'save_rejected'}[op]
    else:
        mine = False
    return str(ev.get('code') or kind) if mine else None


def read_saved_map(path, reported):
    \"\"\"[D8] 게이트가 보고한 저장 경로의 YAML·PGM을 읽고 보고한 해시와 대조한다. 실패는 예외(등록하지 않음).\"\"\"
    out, total = {}, 0
    for ext in ('yaml', 'pgm'):
        f = Path(str(path) + '.' + ext)
        want = (reported or {}).get(f.name)
        if f.is_symlink() or not f.is_file():
            raise ValueError('FILES_NOT_READABLE:' + f.name)
        total += f.stat().st_size
        if total > SAVE_FILE_LIMIT:
            raise ValueError('TOO_LARGE')
        data = f.read_bytes()
        if not isinstance(want, str) or hashlib.sha256(data).hexdigest() != want:
            raise ValueError('HASH_MISMATCH:' + f.name)
        out[ext] = (data, want)
    return out
""")
sub("""        with self.lock:
            self.ops.append({'op': op, 'ack': ack, 'since': time.monotonic(), 'events': len(self.events)})
""", """        with self.lock:
            self.ops.append({'op': op, 'ack': ack, 'since': time.monotonic(), 'events': len(self.events),
                             'name': p.get('name'), 'command_id': cmd.get('command_id'),
                             'registry_target': p.get('registry_target') if op == 'save' else None})
""")
start = text.index("""                for ev in new:
                    if ev.get('type') in ('arm_rejected'""")
end = text.index("""                    self.ops.remove(item)
""", text.index("""                elif failed or now - item['since'] > 25:""", start)) + len("""                    self.ops.remove(item)
""")
text = text[:start] + """                for ev in new:
                    failed = op_rejection(item, ev) or failed
                    if (op == 'save' and ev.get('type') == 'save_result'
                            and Path(str(ev.get('path'))).name == item.get('name')):
                        if not ev.get('ok'):
                            failed = 'SAVE_FAILED'
                        elif not item.get('registry_target'):
                            done = 'saved %s · Registry 미등록(층 미지정)' % ev.get('path')
                        elif 'upload' not in item:
                            self._start_save_upload(item, ev)
                upload = item.get('upload')
                if upload is not None:
                    if upload['result'] is not None:
                        done, failed = upload['result']
                    elif now - upload['since'] > SAVE_UPLOAD_TIMEOUT_S:
                        done, failed = None, 'SAVED_REGISTRATION_UNCONFIRMED: no server answer; check the map list; files %s' % upload['path']
                if done:
                    item['ack']('SUCCEEDED', done)
                    self.ops.remove(item)
                elif failed or (upload is None and now - item['since'] > OP_TIMEOUT_S):
                    item['ack']('FAILED', str(failed or 'NO_STATE_EVIDENCE_TIMEOUT'))
                    self.ops.remove(item)
""" + text[end:]
sub("""    # ---- 게이트 결과 ----""", """    # ---- [D8] 저장 지도 등록 ----
    def _start_save_upload(self, item, ev):
        \"\"\"rclpy 타이머를 막지 않게 별도 스레드에서 읽고 올린다. 결과 (done, failed)는 다음 tick이 읽는다.\"\"\"
        path = str(ev.get('path'))
        item['upload'] = upload = {'since': time.monotonic(), 'result': None, 'path': path}

        def work():
            try:
                files = read_saved_map(path, ev.get('files'))
                body = {'robot_id': self.core.robot_id, 'agent_boot_id': self.core.boot_id, 'command_id': item['command_id'],
                        'gate_sha256': {k + '_sha256': v[1] for k, v in files.items()}, 'grid_hash': ev.get('grid_hash'),
                        **{k + '_b64': base64.b64encode(v[0]).decode('ascii') for k, v in files.items()}}
                res = self.core.http.post('/agent/distributed-save', body, timeout=SAVE_UPLOAD_TIMEOUT_S - 2)
                upload['result'] = ('saved %s · registered %s (UNVERIFIED)' % (path, res['map_version_id']), None)
            except Exception as exc:                       # noqa: BLE001 — 저장은 됐고 등록만 실패했음을 구분해 올린다
                upload['result'] = (None, ('SAVED_NOT_REGISTERED: %s; files %s' % (exc, path))[:300])
        threading.Thread(target=work, daemon=True).start()

    # ---- 게이트 결과 ----""")
for mod in ('base64', 'hashlib'):
    if '\nimport %s\n' % mod not in text:
        sub('import argparse\n', 'import argparse\nimport %s\n' % mod)
if 'from pathlib import Path\n' not in text:
    sub('import threading\n', 'import threading\n')
    first = text.index('\nimport rclpy')
    text = text[:first] + '\nfrom pathlib import Path' + text[first:]
p.write_text(text)
print('agent edits applied')
