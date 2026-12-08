"""취소 응답 확인기 격리 시험(격리 netns의 loopback·사설 /dev/shm 안에서만. 실제 Nav2·로봇·운영 서버 없음).

사용: run_proof_tests.py <nav_proof_node> <결과 폴더> <plain|secure> [시나리오...]
각 점검은 기대와 실제를 함께 남긴다. 종료 0 = 모든 점검 PASS. '한계' 시나리오는 통과가 안전을 뜻하지 않으며 이름에 limitation이 붙는다.
secure는 <결과 폴더>에 정책을 만들고 키 저장소를 /tmp(namespace tmpfs)에 만들어 SROS2 Enforce로 돌린다.
"""
import json
import os
import queue
import resource
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
BINARY, OUT, MODE = Path(sys.argv[1]).resolve(), Path(sys.argv[2]).resolve(), sys.argv[3]
FAKE = HERE / 'fake_nodes.py'
ACTION = '/d5/nav2/navigate_to_pose/_action/'
STATUS, CANCEL = ACTION + 'status', ACTION + 'cancel_goal'
SETTLE = 2.5          # [s] 발견·보관 표본 전달 대기
results = []
procs = []
counter = [0]


def no_core():
    resource.setrlimit(resource.RLIMIT_CORE, (0, 0))


class Proc:
    def __init__(self, label, argv, env):
        counter[0] += 1
        self.label = '%02d-%s' % (counter[0], label)
        self.err = open(OUT / (self.label + '.err'), 'x')
        self.p = subprocess.Popen(argv, env=env, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=self.err, text=True,
                                  preexec_fn=no_core)
        self.lines, self.q = [], queue.Queue()
        threading.Thread(target=self._read, daemon=True).start()
        procs.append(self)

    def _read(self):
        for line in self.p.stdout:
            self.lines.append(line.rstrip('\n'))
            self.q.put(line.rstrip('\n'))
        self.q.put(None)

    def expect(self, test, timeout=15.0):
        end = time.time() + timeout
        while time.time() < end:
            try:
                line = self.q.get(timeout=max(0.01, end - time.time()))
            except queue.Empty:
                break
            if line is None:
                return None
            if test(line):
                return line
        return None

    def stop(self, sig=signal.SIGINT):
        if self.p.poll() is None:
            self.p.send_signal(sig)
            try:
                self.p.wait(timeout=8)
            except subprocess.TimeoutExpired:
                self.p.kill()
                self.p.wait(timeout=5)

    def stderr_text(self):
        self.err.flush()
        return (OUT / (self.label + '.err')).read_text(errors='replace')


class Env:
    def __init__(self, domain, enclave_root=None):
        self.domain, self.keystore = domain, enclave_root

    def of(self, enclave=None):
        env = {**os.environ, 'ROS_DOMAIN_ID': str(self.domain), 'ROS_LOCALHOST_ONLY': '1', 'RMW_IMPLEMENTATION': 'rmw_fastrtps_cpp',
               'RCUTILS_LOGGING_BUFFERED_STREAM': '0'}
        if self.keystore:
            env.update({'ROS_SECURITY_ENABLE': 'true', 'ROS_SECURITY_STRATEGY': 'Enforce', 'ROS_SECURITY_KEYSTORE': str(self.keystore),
                        'ROS_SECURITY_ENCLAVE_OVERRIDE': '/proto/' + enclave})
        return env

    def fake(self, mode, tag, delay=0.0, enclave='server', wait=True):
        p = Proc('%s-%s' % (tag, mode.replace('+', '_')), [sys.executable, '-s', '-u', str(FAKE), mode, tag, str(delay)], self.of(enclave))
        if wait:
            want = 'GOAL_ACCEPTED' if mode == 'goal' else 'ready'
            if p.expect(lambda line: line == want) is None:
                raise RuntimeError('fake %s did not report %s' % (mode, want))
        return p

    def goal(self):
        g = self.fake('goal', 'goal', enclave='goal')
        g.p.wait(timeout=10)

    def prober(self, enclave='proof', timeout_ms=1500, wait=True):
        p = Proc('prober', [str(BINARY), '--timeout-ms', str(timeout_ms), '--settle-ms', '300'], self.of(enclave))
        if wait and p.expect(lambda line: '"kind":"ready"' in line) is None:
            raise RuntimeError('prober not ready: %s' % p.stderr_text()[-400:])
        return p


def ask(prober, token, timeout=15.0):
    prober.p.stdin.write('req %s\n' % token)
    prober.p.stdin.flush()
    line = prober.expect(lambda x: '"kind":"verdict"' in x and '"token":"%s"' % token in x, timeout)
    return None if line is None else json.loads(line)


def mine(v):
    return [r for r in (v or {}).get('replies', []) if r['mine']]


def check(scenario, name, ok, detail=''):
    results.append({'scenario': scenario, 'name': name, 'status': 'PASS' if ok else 'FAIL', 'detail': detail})
    print('[%s] %s %s %s' % ('PASS' if ok else 'FAIL', scenario, name, json.dumps(detail, default=str)[:400]), flush=True)
    return ok


def prefix(guid):
    return None if guid is None else guid[:24]


# ---------------------------------------------------------------- 보안 없는 구성
def normal(env, s):
    server = env.fake('action', 'server')
    env.goal()
    p = env.prober()
    time.sleep(SETTLE)
    a = ask(p, 'a1')
    check(s, 'verdict_is_proof', a and a['verdict'] == 'PROOF', a)
    if a and mine(a):
        r = mine(a)[0]
        check(s, 'reply_writer_shares_participant_with_status_writer',
              prefix(r['reply_writer']) == prefix(a['status_writer']) and r['reply_writer'] != a['status_writer'],
              {'reply': r['reply_writer'], 'status': a['status_writer']})
        check(s, 'reply_bound_to_this_request', r['related_sequence'] == a['sequence'] and len(mine(a)) == 1, r)
        check(s, 'cancel_reached_server_and_lists_goal', len(r['goals_canceling']) == 1 and 'CANCEL_GOAL' in server.lines,
              (r['goals_canceling'], server.lines[-3:]))
    b = ask(p, 'a2')
    check(s, 'second_request_has_its_own_sequence', b and a and b['verdict'] == 'PROOF' and b['sequence'] > a['sequence']
          and mine(b) and mine(b)[0]['related_sequence'] == b['sequence'], b)


def foreign(env, s):
    env.fake('action', 'server')
    env.goal()
    p1, p2 = env.prober(), env.prober()
    time.sleep(SETTLE)
    other = ask(p2, 'other')
    time.sleep(0.5)
    a = ask(p1, 'a1')
    check(s, 'other_clients_reply_reaches_my_reader_but_is_excluded', a and a['stale_replies'] >= 1 and len(mine(a)) == 1
          and a['verdict'] == 'PROOF' and other and other['verdict'] == 'PROOF', {'mine': a, 'other': other})
    for i in range(3):
        p1.p.stdin.write('req c%d\n' % i)
        p2.p.stdin.write('req d%d\n' % i)
        p1.p.stdin.flush()
        p2.p.stdin.flush()
        x = p1.expect(lambda line: '"token":"c%d"' % i in line)
        y = p2.expect(lambda line: '"token":"d%d"' % i in line)
        x, y = x and json.loads(x), y and json.loads(y)
        check(s, 'concurrent_%d_each_gets_exactly_its_own' % i, x and y and x['verdict'] == y['verdict'] == 'PROOF'
              and len(mine(x)) == len(mine(y)) == 1 and mine(x)[0]['related_writer'] != mine(y)[0]['related_writer'],
              {'x': x and (x['verdict'], x['replies']), 'y': y and (y['verdict'], y['replies'])})


def fresh_server(env, s):
    server = env.fake('action', 'server')
    p = env.prober()
    time.sleep(SETTLE)
    a = ask(p, 'a1')
    check(s, 'server_without_status_is_blocked_although_graph_shows_one',
          a and a['verdict'] == 'NO_STATUS_FROM_SERVER' and len(a['status_graph']) == 1, a)
    check(s, 'stop_request_was_still_delivered_and_answered', len(mine(a)) == 1, a)
    server.stop()


def wrong_sender(env, s):
    env.fake('status', 'statusonly')
    other = env.fake('service', 'other')
    p = env.prober()
    time.sleep(SETTLE)
    a = ask(p, 'a1')
    check(s, 'reply_from_another_participant_is_rejected', a and a['verdict'] == 'PARTICIPANT_MISMATCH' and len(mine(a)) == 1, a)
    check(s, 'stop_request_reached_the_responder', 'CANCEL_RECEIVED' in other.lines, other.lines)


def two_servers(env, s):
    first = env.fake('action', 'server')
    env.goal()
    second = env.fake('action', 'server2')
    env.goal()
    p = env.prober()
    time.sleep(SETTLE)
    a = ask(p, 'a1')
    check(s, 'two_servers_are_blocked', a and a['verdict'] == 'STATUS_PUBLISHER_NOT_UNIQUE', a)
    check(s, 'stop_request_reached_both', a and len(mine(a)) == 2, (a, first.lines, second.lines))


def extra_service_same_participant(env, s):
    server = env.fake('action+extra', 'server')
    env.goal()
    p = env.prober()
    time.sleep(SETTLE)
    a = ask(p, 'a1')
    check(s, 'second_reply_writer_in_same_participant_is_blocked', a and a['verdict'] == 'REPLY_WRITER_NOT_UNIQUE', a)
    check(s, 'both_writers_answered_with_one_participant',
          len(mine(a)) == 2 and len({prefix(r['reply_writer']) for r in mine(a)}) == 1
          and len({r['reply_writer'] for r in mine(a)}) == 2, mine(a))
    check(s, 'stop_request_reached_server', 'CANCEL_GOAL' in server.lines or 'CANCEL_RECEIVED' in server.lines, server.lines)


def limitation_same_participant_other_node(env, s):
    env.fake('status+service2', 'server')
    p = env.prober()
    time.sleep(SETTLE)
    a = ask(p, 'a1')
    check(s, 'limitation_other_node_in_same_participant_is_not_distinguished', a and a['verdict'] == 'PROOF',
          {'note': 'status와 cancel이 다른 노드의 것이어도 같은 participant면 PROOF. 이것은 안전 보장이 아니라 확인된 한계다', 'v': a})


def late_reply(env, s):
    env.fake('status+service', 'server', delay=2.5)
    p = env.prober(timeout_ms=1500)
    time.sleep(SETTLE)
    a = ask(p, 'a1')
    b = ask(p, 'a2')
    time.sleep(7.0)
    c = ask(p, 'a3')
    check(s, 'slow_reply_is_no_proof', a and b and c and {a['verdict'], b['verdict'], c['verdict']} == {'NO_REPLY'},
          [x and x['verdict'] for x in (a, b, c)])
    check(s, 'late_reply_never_counts_for_a_later_request',
          all(r['related_sequence'] == v['sequence'] for v in (a, b, c) if v for r in mine(v)) and c and c['stale_replies'] >= 1,
          [(v['sequence'], v['stale_replies'], [(r['related_sequence'], r['mine']) for r in v['replies']]) for v in (a, b, c) if v])


def restart(env, s):
    first = env.fake('action', 'server')
    env.goal()
    p = env.prober()
    time.sleep(SETTLE)
    a = ask(p, 'a1')
    check(s, 'before_restart_proof', a and a['verdict'] == 'PROOF', a)
    first.stop()
    time.sleep(SETTLE)
    gone = ask(p, 'a2')
    check(s, 'no_server_is_blocked', gone and gone['verdict'] != 'PROOF', gone)
    env.fake('action', 'server')
    time.sleep(SETTLE)
    b = ask(p, 'a3')
    check(s, 'new_server_without_status_is_blocked_old_status_does_not_count',
          b and b['verdict'] == 'NO_STATUS_FROM_SERVER' and a and b['status_writer'] == a['status_writer'], b)
    env.goal()
    time.sleep(1.0)
    c = ask(p, 'a4')
    check(s, 'new_server_with_its_own_status_is_proof_with_a_new_participant',
          c and c['verdict'] == 'PROOF' and prefix(c['status_writer']) != prefix(a['status_writer']), c)


def abrupt_restart(env, s):
    first = env.fake('action', 'server')
    env.goal()
    p = env.prober()
    time.sleep(SETTLE)
    ask(p, 'a1')
    first.stop(signal.SIGKILL)
    env.fake('action', 'server')
    time.sleep(SETTLE)
    b = ask(p, 'a2')
    check(s, 'killed_server_still_listed_or_gone_never_proof_for_new_server_without_status',
          b and b['verdict'] != 'PROOF', b)


def no_reply(env, s):
    server = env.fake('status+service', 'server', delay=-1)
    p = env.prober()
    time.sleep(SETTLE)
    a = ask(p, 'a1')
    check(s, 'missing_reply_is_no_proof', a and a['verdict'] == 'NO_REPLY' and not mine(a), a)
    check(s, 'request_was_delivered', 'CANCEL_RECEIVED' in server.lines, server.lines)
    server.stop(signal.SIGKILL)


def receiver_exit(env, s):
    env.fake('status+service', 'server', delay=1.0)
    p = env.prober()
    time.sleep(SETTLE)
    p.p.stdin.write('req a1\n')
    p.p.stdin.flush()
    time.sleep(0.3)
    p.p.kill()
    line = p.expect(lambda x: '"kind":"verdict"' in x, 5)
    check(s, 'killed_receiver_emits_no_verdict', line is None and p.p.wait(timeout=5) == -signal.SIGKILL, (line, p.p.returncode))
    q = env.prober()
    q.p.stdin.close()
    check(s, 'closed_input_ends_the_receiver', q.p.wait(timeout=10) == 0, q.p.returncode)
    r = env.prober()
    r.p.stdin.write('hello\nreq BAD TOKEN\n')
    r.p.stdin.flush()
    check(s, 'malformed_request_lines_produce_no_verdict', r.expect(lambda x: '"kind":"verdict"' in x, 3) is None, r.stderr_text()[-200:])


def writer_nodes(env, s, enclaves=('server', 'server', 'server'), tags=('w1', 'w2')):
    import rclpy
    for i, tag in enumerate(tags):
        env.fake('writers', tag, enclave=enclaves[i])
    context = rclpy.context.Context()
    old = dict(os.environ)
    os.environ.update(env.of(enclaves[-1]))
    try:
        rclpy.init(context=context, domain_id=env.domain)
        node = rclpy.create_node('fake_observer', context=context, start_parameter_services=False, enable_rosout=False)
        end, found = time.time() + 15, []
        while time.time() < end and len(found) < 3 * len(tags):
            time.sleep(0.2)
            found = node.get_publishers_info_by_topic('/proto/writers')
        guids = {i.node_name: bytes(i.endpoint_gid)[:16].hex() for i in found}
        node.destroy_node()
        rclpy.shutdown(context=context)
    finally:
        os.environ.clear()
        os.environ.update(old)
    return guids


def identity(env, s):
    g = writer_nodes(env, s)
    a, b, c, d = (g.get(n) for n in ('fake_w1', 'fake_w1_second', 'fake_w1_ctx2', 'fake_w2'))
    check(s, 'nodes_in_one_context_share_the_participant_prefix_but_not_the_writer', a and b and a[:24] == b[:24] and a != b, g)
    check(s, 'second_context_in_same_process_is_another_participant', a and c and a[:24] != c[:24], g)
    check(s, 'another_process_is_another_participant', a and d and a[:24] != d[:24], g)


PLAIN = [normal, foreign, fresh_server, wrong_sender, two_servers, extra_service_same_participant,
         limitation_same_participant_other_node, late_reply, restart, abrupt_restart, no_reply, receiver_exit, identity]


# ---------------------------------------------------------------- SROS2 Enforce
def roles():
    server = {'serve': [ACTION + n for n in ('send_goal', 'cancel_goal', 'get_result')],
              'pub': [ACTION + 'feedback', STATUS, '/proto/writers', '/parameter_events'], 'sub': ['/parameter_events']}
    proof = {'sub': [STATUS, '/parameter_events'], 'call': [CANCEL]}
    table = {
        'server': server,
        'goal': {'call': server['serve'], 'sub': [ACTION + 'feedback', STATUS, '/parameter_events'], 'pub': ['/parameter_events']},
        'proof': proof,
        'proof_noreply': {'sub': proof['sub']},
        'proof_nostatus': {'sub': ['/parameter_events'], 'call': [CANCEL]},
        'rogue_denied': {'pub': ['/parameter_events'], 'sub': ['/parameter_events']},
        'rogue_allowed': {'pub': ['/parameter_events'], 'sub': ['/parameter_events'], 'serve': [CANCEL]},
        'other_identity': {'pub': ['/proto/writers', '/parameter_events'], 'sub': ['/parameter_events']},
    }
    return {'/proto/' + k: {'node': 'd5_nav_cancel_proof' if k.startswith('proof') else 'fake_' + k, 'common': False, **v}
            for k, v in table.items()}


def make_keystore():
    sys.path.insert(0, os.environ['PROTO_POLICY_TOOL'])
    import make_policy
    policy = OUT / 'policy.xml'
    policy.write_text(make_policy.render(roles()))
    keystore = Path('/tmp/proto-ks')
    env = {**os.environ, 'ROS_DOMAIN_ID': '220'}
    with open(OUT / 'sec_setup.log', 'x') as log:
        for args in (['create_keystore', str(keystore)], ['generate_artifacts', '-k', str(keystore), '-p', str(policy)]):
            subprocess.run(['ros2', 'security', *args], env=env, stdout=log, stderr=log, check=True, timeout=120)
    return keystore


def secure_proof(env, s):
    server = env.fake('action', 'server')
    env.goal()
    p = env.prober()
    time.sleep(SETTLE)
    a = ask(p, 'a1')
    check(s, 'enforced_security_positive_control', a and a['verdict'] == 'PROOF' and 'CANCEL_GOAL' in server.lines, a)


def denied_outcome(env, s, enclave):
    env.fake('action', 'server')
    env.goal()
    p = env.prober(enclave=enclave, wait=False)
    ready = p.expect(lambda x: '"kind":"ready"' in x, 10)
    verdict = None
    if ready is not None:
        time.sleep(SETTLE)
        verdict = ask(p, 'a1', 8)
    try:
        code = p.p.wait(timeout=2)
    except subprocess.TimeoutExpired:
        code = None
    text = p.stderr_text()
    denial = [line[:220] for line in text.splitlines() if 'not found in allow rule' in line or 'SECURITY' in line][:3]
    check(s, 'denied_receiver_never_yields_proof', verdict is None or verdict['verdict'] != 'PROOF',
          {'ready': ready is not None, 'verdict': verdict, 'returncode': code, 'denial_text': denial, 'stderr_tail': text[-300:]})
    check(s, 'outcome_recorded', True, {'returncode': code, 'signal': -code if isinstance(code, int) and code < 0 else None})


def secure_denied_reply(env, s):
    denied_outcome(env, s, 'proof_noreply')


def secure_denied_status(env, s):
    denied_outcome(env, s, 'proof_nostatus')


def secure_rogue_denied(env, s):
    env.fake('action', 'server')
    env.goal()
    rogue = env.fake('service', 'rogue_denied', enclave='rogue_denied', wait=False)
    came_up = rogue.expect(lambda x: x == 'ready', 10) is not None
    p = env.prober()
    time.sleep(SETTLE)
    a = ask(p, 'a1')
    check(s, 'unauthorised_responder_cannot_join', not came_up and a and a['verdict'] == 'PROOF' and len(mine(a)) == 1,
          {'rogue_ready': came_up, 'rogue_returncode': rogue.p.poll(), 'verdict': a, 'rogue_stderr_tail': rogue.stderr_text()[-300:]})


def secure_rogue_allowed(env, s):
    env.fake('action', 'server')
    env.goal()
    env.fake('service', 'rogue_allowed', enclave='rogue_allowed')
    p = env.prober()
    time.sleep(SETTLE)
    a = ask(p, 'a1')
    check(s, 'second_authorised_responder_is_blocked_by_uniqueness', a and a['verdict'] != 'PROOF' and len(mine(a)) == 2, a)


def secure_identity(env, s):
    g = writer_nodes(env, s, enclaves=('server', 'server', 'other_identity', 'server'), tags=('w1', 'w2', 'other_identity'))
    same_a, same_b, other = g.get('fake_w1'), g.get('fake_w2'), g.get('fake_other_identity')

    def shared(x, y):
        return next((i for i, (a, b) in enumerate(zip(x, y)) if a != b), len(x)) // 2 if x and y else None
    check(s, 'prefix_bytes_observed_for_same_and_different_identity', bool(same_a and same_b and other and same_a[:24] != same_b[:24]),
          {'guids': g, 'shared_bytes_same_identity': shared(same_a, same_b), 'shared_bytes_other_identity': shared(same_a, other)})


SECURE = [secure_proof, secure_denied_reply, secure_denied_status, secure_rogue_denied, secure_rogue_allowed, secure_identity]


def main():
    OUT.mkdir(parents=True, exist_ok=False)
    wanted = sys.argv[4:]
    keystore = make_keystore() if MODE == 'secure' else None
    for index, scenario in enumerate(SECURE if MODE == 'secure' else PLAIN):
        name = scenario.__name__
        if wanted and name not in wanted:
            continue
        env = Env(220 if keystore else 40 + index, keystore)
        start = len(procs)
        try:
            scenario(env, name)
        except Exception as exc:                      # 시험 도구의 실패도 FAIL로 남긴다
            check(name, 'scenario_completed', False, repr(exc)[:600])
        finally:
            for p in procs[start:][::-1]:
                p.stop()
            time.sleep(1.0)
    summary = {s: sum(r['status'] == s for r in results) for s in ('PASS', 'FAIL')}
    transcripts = {p.label: {'returncode': p.p.poll(), 'stdout': p.lines[-60:]} for p in procs}
    with open(OUT / 'result.json', 'x') as f:
        json.dump({'mode': MODE, 'summary': summary, 'checks': results, 'processes': transcripts}, f, indent=1, default=str)
    print('PROOF_TESTS', MODE, summary, flush=True)
    return 0 if results and not summary['FAIL'] else 1


if __name__ == '__main__':
    sys.exit(main())
