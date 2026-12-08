#!/usr/bin/env python3
"""[노트북] 현장 명령·정지 원인 기록기. 로봇에 접속하지 않고 아무것도 보내지 않는다. 표준 라이브러리만 쓴다.

사용
  cue.py <세션 폴더> --mode nav|rc --purpose train|devval|final|failure|terrain --place <장소> [--ramp-verified "<근거>"]

입력(한 줄 + Enter)
  e <행동> [k=v ...]              구간 시작         예) e command_stop     e same_scene scene=A1
  p <명령종류> <원문> [| k=v ...]  명령 대기(아직 기록 시각 아님)   예) p stop 멈춰
  (빈 Enter)                       대기 중인 명령을 '지금' 입력한 것으로 기록
  c <명령종류> <원문> [| k=v ...]  명령을 바로 기록   예) c goal 의자 앞으로 가 | target=chair side=left dist_m=1.5
  s <정지원인>                     관찰한 정지 원인  예) s command_stop
  d ok|fail|abort [메모]           구간 끝
  v <설명>                         외부 고정 영상이 바퀴·바닥 표식을 찍고 있음(없으면 정지는 odom_only)
  n <메모>      x <번호> <설명>    메모 / 앞 기록에 대한 사후 설명(사후 표시가 붙고 명령 정답으로 쓰지 않는다)
  ?             행동·명령·원인 목록          q  끝

학습 메모
  * 시각은 Enter 를 받은 순간의 노트북 시계(time.time, 초)다. LIMO 시계와의 차이는 session.sh clock 으로 재서 검사기가 더한다.
  * 명령을 먼저 대기(p)해 두고 빈 Enter 로 쏘면, 글자를 치는 시간이 명령 시각에 섞이지 않는다. 순서는 항상
    '빈 Enter → 바로 행동(웹 취소·스틱 놓기)'이다. 행동 뒤에 누르면 검사기가 '명령 때 이미 정지'로 보고 정답에서 뺀다.
  * 이 기록의 명령은 '운전자가 선언한 의도'다. 리모컨 스틱 값은 ROS 에 나오지 않으므로 로봇이 그 글을 입력받았다는 뜻이 아니다.
  * 파일은 덧붙이기만 한다. 줄마다 fsync 해서 노트북이 꺼져도 그때까지의 줄이 남는다.
"""
import argparse
import json
import os
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from labels import BEHAVIORS, COMMAND_TYPES, MODES, PURPOSES, SEEN_PLACES, STOP_CAUSES  # noqa: E402

SCHEMA = 'd53.cue.v1'


class Reject(Exception):
    pass


def keyvals(words):
    out = {}
    for w in words:
        k, sep, v = w.partition('=')
        if not sep or not k:
            raise Reject('k=v 형식이 아니다: ' + w)
        out[k] = v
    return out


class Session:
    def __init__(self, folder, mode, purpose, place, ramp=None, clock=time.time, echo=print):
        if mode not in MODES or purpose not in PURPOSES or not place.strip():
            raise Reject('mode·purpose·place 확인')
        if purpose == 'final' and place.strip().lower() in SEEN_PLACES:
            raise Reject('독립 최종 시험은 새 장소여야 한다: %s 에는 이미 학습·개발 자료가 있다(devval 을 쓴다)' % place)
        self.path = Path(folder) / 'cues.jsonl'
        Path(folder).mkdir(parents=True, exist_ok=True)
        self.clock, self.echo, self.ramp = clock, echo, ramp
        self.seq, self.episode, self.number, self.pending = 0, None, 0, None
        head = {'mode': mode, 'purpose': purpose, 'place': place.strip()}
        old = [json.loads(x) for x in self.path.read_text(encoding='utf-8').splitlines() if x.strip()] if self.path.exists() else []
        if old:
            first = old[0]
            # 한 세션은 목적·장소·방식이 하나다. 최종 시험 자료가 학습 자료와 한 폴더에 섞이지 않게 하는 장치.
            if any(first.get(k) != v for k, v in head.items()):
                raise Reject('기존 세션과 mode/purpose/place 가 다르다. 새 세션 폴더를 쓴다')
            self.seq = old[-1]['seq']
            for r in old:
                if r['type'] == 'ep_begin':
                    self.number, self.episode = self.number + 1, r['episode']
                elif r['type'] == 'ep_end':
                    self.episode = None
            if self.episode:
                self.write('ep_end', result='interrupted', note='기록기가 다시 시작됨')
                self.episode = None
        else:
            self.write('session', ramp_verified=ramp, **head)

    def write(self, kind, at=None, source='live', **fields):
        self.seq += 1
        row = dict(schema=SCHEMA, seq=self.seq, type=kind, laptop_epoch=round(self.clock() if at is None else at, 4),
                   source=source, episode=self.episode, **fields)
        if kind == 'session':
            row.update(fields)
        with open(self.path, 'a', encoding='utf-8') as f:
            f.write(json.dumps(row, ensure_ascii=False) + '\n')
            f.flush()
            os.fsync(f.fileno())
        self.echo('#%d %s %s %s' % (self.seq, time.strftime('%H:%M:%S', time.localtime(row['laptop_epoch'])), kind,
                                    ' '.join('%s=%s' % kv for kv in fields.items() if kv[1] not in (None, {}, ''))))
        return row

    def need_episode(self):
        if not self.episode:
            raise Reject('열린 구간이 없다(e <행동> 먼저)')

    def command_fields(self, rest):
        body, _, meta = rest.partition('|')
        kind, _, text = body.strip().partition(' ')
        if kind not in COMMAND_TYPES or not text.strip():
            raise Reject('c <%s> <원문>' % '|'.join(COMMAND_TYPES))
        return {'command_type': kind, 'text': text.strip(), 'meta': keyvals(meta.split())}

    def handle(self, line):
        """입력 한 줄을 처리한다. 끝내야 하면 False."""
        now = self.clock()                                # 해석보다 먼저 시각을 잡는다
        line = line.strip()
        if not line:
            if self.pending:
                self.need_episode()
                self.write('command', at=now, **self.pending)
                self.pending = None
            return True
        op, _, rest = line.partition(' ')
        rest = rest.strip()
        if op == 'e':
            if self.episode:
                raise Reject('앞 구간을 d 로 끝낸다: ' + self.episode)
            name, *extra = rest.split() or ['']
            if name not in BEHAVIORS:
                raise Reject('행동: ' + ' '.join(BEHAVIORS))
            if name == 'ramp' and not self.ramp:
                raise Reject('경사로는 안전 확인 근거(--ramp-verified)가 있는 세션에서만')
            meta = keyvals(extra)
            if name == 'same_scene' and not meta.get('scene'):
                raise Reject('same_scene 은 scene=<이름> 이 필요하다(같은 장면을 묶는 키)')
            self.number += 1
            self.episode = 'E%02d' % self.number
            self.write('ep_begin', at=now, behavior=name, meta=meta)
        elif op == 'p':
            self.need_episode()
            self.pending = self.command_fields(rest)
            self.echo('대기: %(command_type)s "%(text)s" — 빈 Enter 를 누른 뒤 바로 행동' % self.pending)
        elif op == 'c':
            self.need_episode()
            self.write('command', at=now, **self.command_fields(rest))
        elif op == 's':
            self.need_episode()
            if rest not in STOP_CAUSES:
                raise Reject('원인: ' + ' '.join(STOP_CAUSES))
            self.write('stop_cause', at=now, cause=rest)
        elif op == 'd':
            self.need_episode()
            result, _, note = rest.partition(' ')
            if result not in ('ok', 'fail', 'abort'):
                raise Reject('d ok|fail|abort [메모]')
            self.write('ep_end', at=now, result=result, note=note)
            self.episode, self.pending = None, None
        elif op == 'v':
            self.need_episode()
            if not rest:
                raise Reject('v <외부 영상 파일·기기·장면 설명>')
            self.write('ext_video', at=now, text=rest)
        elif op == 'n':
            self.write('note', at=now, text=rest)
        elif op == 'x':
            ref, _, text = rest.partition(' ')
            if not ref.isdigit() or not 0 < int(ref) <= self.seq or not text:
                raise Reject('x <기록 번호> <설명>')
            self.write('posthoc', at=now, source='posthoc', ref=int(ref), text=text)
        elif op == '?':
            for title, table in (('행동', BEHAVIORS), ('원인', STOP_CAUSES)):
                self.echo(title + ': ' + ' / '.join('%s=%s' % kv for kv in table.items()))
            self.echo('명령종류: ' + ' '.join(COMMAND_TYPES))
        elif op == 'q':
            if self.episode:
                self.write('ep_end', at=now, result='abort', note='구간이 열린 채 종료')
                self.episode = None
            return False
        else:
            raise Reject('모르는 입력(? 로 목록)')
        return True


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('folder')
    ap.add_argument('--mode', required=True, choices=list(MODES))
    ap.add_argument('--purpose', required=True, choices=list(PURPOSES))
    ap.add_argument('--place', required=True)
    ap.add_argument('--ramp-verified', help='경사로 안전 확인 근거(누가·무엇을 확인했는지)')
    a = ap.parse_args(argv)
    try:
        s = Session(a.folder, a.mode, a.purpose, a.place, a.ramp_verified)
    except Reject as exc:
        print('거부:', exc, file=sys.stderr)
        return 2
    print('기록 파일:', s.path, '(? 목록, q 끝)')
    while True:
        try:
            line = input('%s> ' % (s.episode or '-'))
        except (EOFError, KeyboardInterrupt):
            line = 'q'
        try:
            if not s.handle(line):
                return 0
        except Reject as exc:
            print('거부:', exc)                          # 거부된 줄은 기록하지 않는다


if __name__ == '__main__':
    sys.exit(main())
