#!/usr/bin/env python3
"""[시험 전용] 4C 프레임 위반 주입기: 진짜 수신부와 central_net 사이에 끼어 프레임 하나를 바꾼다.

데이터 흐름: 진짜 clock_ingest_node ─새 socketpair→ 이 중계기 ─실행기가 준 --fd→ central_net. 실행기에는 수신부 자리에 이 파일을 준다
  (D5_CLOCK_INGEST=<이 파일>, D5_REAL_INGEST=<수신부 실행 파일>). 평소에는 프레임을 그대로 전달하고, $D5_OUT/frame_inject 파일이
  생기면 그 종류의 위반을 **한 번** 넣는다. 넣기 직전의 시각(tw)을 $D5_OUT/frame_inject.json에 남긴다.
delay100·delay1200은 위반이 아니라 **전달 지연**이다: 그때부터 모든 프레임을 그 시간만큼 늦게(순서 유지) 넘긴다. 내용(rx_mono 포함)은
  바꾸지 않으므로 Central은 늦게 받은 증거를 수신부 시각 기준으로 낡게 본다.
시작 보류(D5_RELAY_HOLD=1): 첫 생존 신호 **전** 구동 차단 시험용. $D5_OUT/ingest_release가 생길 때까지 진짜 수신부를 **띄우지 않는다.**
  그동안 central_net의 통로는 열려 있지만 아무것도 오지 않는다. 프레임을 붙잡거나 버리지 않으므로 낡음·순번 검사에 영향이 없다.
  보류·해제 시각은 $D5_OUT/ingest_hold.json에 남긴다.
시계: tw는 CLOCK_MONOTONIC과 벽시각 [ns/s]. 공식 판정의 시작점은 구동기의 tf이며 tw는 구간 분석용이다.
안전 제약·한계: 통로의 보유자가 하나 늘어나므로(중계기) **이 구성의 실행은 내부 FD 경계(S1·S2)의 확인에 쓰지 않는다.** 제품 구성에
  넣지 않는다. 중계로 생기는 지연이 있어 정상 구간의 시간 측정에도 쓰지 않는다.
"""
import collections
import ctypes
import json
import os
import select
import signal
import socket
import struct
import subprocess
import sys
import time

HEADER = struct.Struct('<4sBBHQQqqq24sI')
HEARTBEAT = 3
# 종류 → 이 위반을 넣을 수 있는 프레임(None = 아무 프레임, HEARTBEAT = 생존 프레임만)
KINDS = {'magic': None, 'version': None, 'oversize': None, 'seq_gap': None, 'seq_repeat': None, 'instance': None, 'stale': None,
         'type4': None, 'partial_eof': None, 'dropped': HEARTBEAT, 'graph9': HEARTBEAT}
STALE_BACK_NS = 1_500_000_000
# 0.1 s: 정상 범위의 지연. 결속의 그래프 신선도 300 ms 때문에 약 0.2 s를 넘는 고정 지연은 자료를 버리게 한다(결과 문서 참조).
DELAYS_S = {'delay100': 0.1, 'delay1200': 1.2}


def mutate(kind, raw):
    """원본 프레임 바이트 → (보낼 바이트, 보낸 뒤 통로를 닫는가)."""
    fields, payload = list(HEADER.unpack_from(raw)), raw[HEADER.size:]
    magic, version, ftype, flags, instance, seq, rx_mono, rx_wall, source, gid, size = range(11)
    if kind == 'partial_eof':
        return raw[:HEADER.size // 2], True
    if kind == 'magic':
        fields[magic] = b'XXXX'
    elif kind == 'version':
        fields[version] = 1
    elif kind == 'oversize':
        payload = b'x' * 4001
    elif kind == 'seq_gap':
        fields[seq] += 1
    elif kind == 'seq_repeat':
        fields[seq] -= 1
    elif kind == 'instance':
        fields[instance] ^= 1
    elif kind == 'stale':
        fields[rx_mono] -= STALE_BACK_NS
    elif kind == 'type4':
        fields[ftype], fields[gid], payload = 4, bytes(24), b'INJECTED'
    elif kind in ('dropped', 'graph9'):
        body = json.loads(payload)
        if kind == 'dropped':
            body['dropped'] = 1
        else:
            body['graph']['health'] = ['%032x' % i + '0' * 16 for i in range(1, 10)]
        payload = json.dumps(body, separators=(',', ':')).encode()
    else:
        raise ValueError('UNKNOWN_KIND')
    fields[size] = len(payload)
    return HEADER.pack(*fields) + payload, False


def split(buffer):
    """완성된 프레임들의 원본 바이트와 남은 조각. 원본이 이미 어긋나 있으면 ValueError."""
    frames, offset = [], 0
    while len(buffer) - offset >= HEADER.size:
        size = HEADER.unpack_from(buffer, offset)[10]
        if buffer[offset:offset + 4] != b'D5CK' or size > 4000:
            raise ValueError('UPSTREAM_FRAME_INVALID')
        end = offset + HEADER.size + size
        if end > len(buffer):
            break
        frames.append(bytes(buffer[offset:end]))
        offset = end
    return frames, buffer[offset:]


def relay(upstream, downstream, control, record):
    """upstream에서 읽어 downstream에 쓴다. control(): 주입할 종류(없으면 None). record(dict): 주입 기록. 반환: 'eof' | 'closed'."""
    buffer, injected, delay, ended = b'', False, 0.0, False
    waiting = collections.deque()                       # (보낼 단조 시각, 바이트). 순서를 지킨다
    while True:
        while waiting and waiting[0][0] <= time.monotonic():
            downstream.sendall(waiting.popleft()[1])
        if ended:
            if not waiting:
                return 'eof'
            time.sleep(max(0.0, waiting[0][0] - time.monotonic()))
            continue
        timeout = max(0.0, waiting[0][0] - time.monotonic()) if waiting else None
        if not select.select([upstream], [], [], timeout)[0]:
            continue
        data = upstream.recv(65536)
        if not data:
            ended = True
            continue
        frames, buffer = split(buffer + data)
        for raw in frames:
            out, close = raw, False
            kind = None if injected else control()
            if kind is not None:
                if kind not in KINDS and kind not in DELAYS_S:
                    raise ValueError('UNKNOWN_KIND')
                fields = HEADER.unpack_from(raw)
                if kind in DELAYS_S or KINDS[kind] is None or fields[2] == KINDS[kind]:
                    if kind in DELAYS_S:
                        delay = DELAYS_S[kind]
                    else:
                        out, close = mutate(kind, raw)
                    injected = True
                    record({'kind': kind, 't_write_mono_ns': time.monotonic_ns(), 't_write_wall': time.time(),
                            'frame_seq': fields[5], 'frame_type': fields[2]})
            if delay:
                waiting.append((time.monotonic() + delay, out))
            else:
                downstream.sendall(out)
            if close:
                return 'closed'


def hold_until(release, record, poll_s=0.05, sleep=time.sleep):
    """release 파일이 생길 때까지 기다린다. 시작·해제 시각을 record에 남긴다(해제 전에는 해제 시각이 없다)."""
    info = {'hold_start_wall': time.time(), 'hold_start_mono': time.monotonic()}
    record(info)
    while not os.path.exists(release):
        sleep(poll_s)
    info.update(release_wall=time.time(), release_mono=time.monotonic())
    record(info)
    return info


def die_with_parent(parent_pid):
    """자식에서 exec 전에: 중계기가 사라지면 SIGKILL. 설정 직후 부모를 확인해 fork와 prctl 사이의 종료를 놓치지 않는다."""
    libc = ctypes.CDLL(None, use_errno=True)

    def apply():
        if libc.prctl(1, int(signal.SIGKILL), 0, 0, 0) != 0:
            raise OSError(ctypes.get_errno(), 'prctl')
        if os.getppid() != parent_pid:
            raise OSError(3, 'parent exited before PR_SET_PDEATHSIG')
    return apply


def main(argv):
    if len(argv) != 2 or not argv[0].startswith('--fd=') or not argv[1].startswith('--clock-qos='):
        print('clock_frame_relay: use --fd=N --clock-qos=…', file=sys.stderr)
        return 2
    real, out = os.environ.get('D5_REAL_INGEST', ''), os.environ.get('D5_OUT', '')
    if not (os.access(real, os.X_OK) and os.path.isdir(out)):
        print('clock_frame_relay: D5_REAL_INGEST/D5_OUT missing', file=sys.stderr)
        return 2
    downstream = socket.socket(fileno=int(argv[0][len('--fd='):]))
    os.set_inheritable(downstream.fileno(), False)
    if os.environ.get('D5_RELAY_HOLD') == '1':
        def save(info):
            tmp = os.path.join(out, 'ingest_hold.tmp')
            with open(tmp, 'w') as f:
                json.dump(info, f)
            os.replace(tmp, os.path.join(out, 'ingest_hold.json'))
        print('clock_frame_relay: holding ingest start', flush=True)
        try:
            hold_until(os.path.join(out, 'ingest_release'), save)
        except KeyboardInterrupt:
            print('clock_frame_relay: ended during hold', flush=True)
            downstream.close()
            return 2
        print('clock_frame_relay: released', flush=True)
    upstream, child_end = socket.socketpair(socket.AF_UNIX, socket.SOCK_STREAM)
    child = subprocess.Popen([real, '--fd=%d' % child_end.fileno(), argv[1]], pass_fds=(child_end.fileno(),),
                             preexec_fn=die_with_parent(os.getpid()))
    child_end.close()

    def control():
        try:
            with open(os.path.join(out, 'frame_inject')) as f:
                return f.read().strip() or None
        except OSError:
            return None

    def record(d):
        with open(os.path.join(out, 'frame_inject.json'), 'w') as f:
            json.dump(d, f)
    try:
        why = relay(upstream, downstream, control, record)
        print('clock_frame_relay: ended %s' % why, flush=True)
        return 0
    except (OSError, ValueError, KeyboardInterrupt) as exc:
        print('clock_frame_relay: ended %s' % type(exc).__name__, flush=True)
        return 2
    finally:
        downstream.close()
        upstream.close()
        if child.poll() is None:
            child.send_signal(signal.SIGINT)
            try:
                child.wait(2)
            except subprocess.TimeoutExpired:
                child.kill()


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
