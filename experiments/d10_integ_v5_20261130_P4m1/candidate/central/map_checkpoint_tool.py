"""지도 체크포인트 조회·검증 도구(ROS 없음, 읽기만). 지도를 불러오거나 주행을 승인하지 않는다.

사용:
  map_checkpoint_tool.py latest <checkpoint_dir> [--session S] [--consistent]   가장 최근의 검증 통과본(JSON)
  map_checkpoint_tool.py verify <ckpt 폴더>                                    한 확정본 재검증
  map_checkpoint_tool.py list <checkpoint_dir>                                 세션·폴더별 상태
출력의 map_yaml을 저장 지도 모드에 쓰려면 운영자가 직접 지정해야 하며, 새 Central 세션에서 위치 확정과 새 승인이 필요하다.
"""
import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import map_checkpoint_core as core                                   # noqa: E402


def _read_only_write_json(path, value):
    raise RuntimeError('read-only tool')


def describe(path: Path, manifest):
    return {'dir': str(path), 'map_yaml': str(path / core.FILES['yaml']), 'posegraph_prefix': str(path / 'graph'),
            'session': manifest['session']['central_session'], 'trigger': manifest['trigger'],
            'finished_wall': manifest['times']['finished_wall'], 'consistency': manifest['consistency'],
            'cells': manifest['integrity']['cells'], 'restore_policy': manifest['restore_policy']}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    sub = ap.add_subparsers(dest='cmd', required=True)
    p = sub.add_parser('latest')
    p.add_argument('root')
    p.add_argument('--session')
    p.add_argument('--consistent', action='store_true')
    sub.add_parser('verify').add_argument('dir')
    sub.add_parser('list').add_argument('root')
    a = ap.parse_args(argv)
    try:
        if a.cmd == 'verify':
            d = Path(a.dir).resolve()
            print(json.dumps({'ok': True, **describe(d, core.CheckpointStore.verify(d))}, ensure_ascii=False, indent=1))
            return 0
        root = Path(a.root).resolve(strict=True)                    # 없는 폴더를 만들지 않는다
        store = core.CheckpointStore(root, _read_only_write_json)
        if a.cmd == 'latest':
            path, skipped = store.latest_valid(a.session, a.consistent)
            if path is None:
                print(json.dumps({'ok': False, 'reason': 'NO_VALID_CHECKPOINT', 'skipped': skipped}, indent=1))
                return 2
            print(json.dumps({'ok': True, 'skipped': skipped, **describe(path, store.verify(path))}, ensure_ascii=False, indent=1))
            return 0
        out = []
        for d in sorted(root.glob('*/ckpt_*')):
            try:
                status = 'CONFIRMED' if not d.name.endswith('.staging') and core.CheckpointStore.verify(d) else \
                    json.loads((d / 'status.json').read_text()).get('status')
            except (OSError, ValueError, core.CheckpointError) as exc:
                status = getattr(exc, 'code', 'UNREADABLE')
            out.append({'dir': str(d), 'status': status})
        print(json.dumps(out, indent=1))
        return 0
    except (OSError, core.CheckpointError) as exc:
        print(json.dumps({'ok': False, 'reason': str(exc)}))
        return 2


if __name__ == '__main__':
    sys.exit(main())
