"""지도 체크포인트 복구 검증 도구. 지도를 운영 시스템에 불러오거나 주행을 승인하지 않는다.

사용:
  map_restore_tool.py survey   <store> [--session S] [--report-dir D]          모든 확정본의 정적 검증(ROS 없음)
  map_restore_tool.py check    <store> <ckpt> [--report-dir D]                 한 확정본의 정적 검증·위치추정 평가·용도(ROS 없음)
  map_restore_tool.py annotate <store> <ckpt> --verdict SUSPECT|REVIEWED_OK --operator 이름 --note 사유 [--override-hint H ...]
  map_restore_isolated.sh      <store> <ckpt> --work-dir W --report-dir D --slam-params P
                               (격리 namespace에서 `restore`를 실행하는 유일한 권장 경로. ROS 런타임 — 미검증)

종료 코드: 0 통과(restore는 GRAPH_RESTORE_VERIFIED), 1 검토 필요, 2 실패·불허, 3 격리 조건 미충족, 4 사용·입출력 오류.
store는 체크포인트 저장 폴더(세션 폴더들의 상위)다.
"""
import argparse
import json
import os
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import map_checkpoint_core as core                                   # noqa: E402
import map_restore_core as restore                                   # noqa: E402

DEFAULT_AGENT_DIR = HERE.parent / 'fleet_control' / 'agent' / 'limo_robot_agent'


def agent_write_json(agent_dir: Path):
    """기존 원자적 JSON 쓰기(limo_robot_agent.local_process.write_json) 재사용."""
    agent_dir = Path(agent_dir).resolve()
    if not (agent_dir / 'limo_robot_agent' / 'local_process.py').is_file():
        raise FileNotFoundError('limo_robot_agent.local_process not found under %s' % agent_dir)
    sys.path.insert(0, str(agent_dir))
    from limo_robot_agent import local_process
    return local_process.write_json


def evaluate(report, graph_result=None):
    localization = restore.localization_status(report)
    return {'static': report.public(), 'graph_restore': graph_result, 'localization': localization,
            'usage': restore.usage(report, graph_result, localization)}


def emit(payload, args, store: Path) -> None:
    if getattr(args, 'report_dir', None):
        payload['report_file'] = str(restore.write_report(Path(args.report_dir), store, payload, agent_write_json(args.agent_dir)))
    print(json.dumps(payload, ensure_ascii=False, indent=1))


def isolation_now():
    return restore.isolation_problems(Path('/proc/net/dev').read_text(), Path('/proc/self/mountinfo').read_text(), dict(os.environ))


def ros_restore(report, args):
    """ROS를 불러오는 유일한 곳. 격리 확인과 정적 검증을 통과한 뒤에만 온다."""
    import rclpy
    from ament_index_python.packages import get_package_prefix
    import map_restore_node
    from map_checkpoint_node import load_agent_saver
    _, local_process = load_agent_saver(args.agent_dir)
    binary = Path(get_package_prefix('slam_toolbox')) / 'lib' / 'slam_toolbox' / 'async_slam_toolbox_node'
    rclpy.init()
    node = None
    try:
        node = map_restore_node.RestoreVerifyNode()

        def loader(copy):
            return map_restore_node.IsolatedSlamLoader(
                node, lambda n, s: rclpy.spin_once(n, timeout_sec=s), local_process, str(binary), Path(args.slam_params),
                copy.directory.parent / (copy.directory.name + '_run'))(copy)

        return restore.run_graph_restore(report, Path(args.work_dir), loader)
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--agent-dir', default=str(DEFAULT_AGENT_DIR))
    sub = ap.add_subparsers(dest='cmd', required=True)
    p = sub.add_parser('survey')
    p.add_argument('store')
    p.add_argument('--session')
    p.add_argument('--report-dir')
    for name in ('check', 'restore', 'annotate'):
        p = sub.add_parser(name)
        p.add_argument('store')
        p.add_argument('checkpoint')
        if name != 'annotate':
            p.add_argument('--report-dir', required=name == 'restore')
        if name == 'restore':
            p.add_argument('--work-dir', required=True)
            p.add_argument('--slam-params', required=True)
        if name == 'annotate':
            p.add_argument('--verdict', required=True, choices=restore.ANNOTATION_VERDICTS)
            p.add_argument('--operator', required=True)
            p.add_argument('--note', required=True)
            p.add_argument('--override-hint', action='append', default=[])
    a = ap.parse_args(argv)
    try:
        if a.cmd == 'restore':                                       # 다른 무엇보다 먼저 격리를 확인한다
            problems = isolation_now()
            if problems:
                print(json.dumps({'ok': False, 'reason': 'ISOLATION_REQUIRED', 'problems': problems,
                                  'hint': 'map_restore_isolated.sh로 실행한다'}, ensure_ascii=False, indent=1))
                return 3
        store = Path(a.store).resolve(strict=True)                   # 없는 저장소를 만들지 않는다
        if a.cmd == 'survey':
            out = restore.survey(store, a.session)
            emit(out, a, store)
            return 0 if out['latest_raster_usable'] else 2
        report = restore.static_verify(store, Path(a.checkpoint))
        if a.cmd == 'annotate':
            path = restore.write_annotation(report, a.verdict, a.operator, a.note, agent_write_json(a.agent_dir),
                                            tuple(a.override_hint))
            print(json.dumps({'ok': True, 'annotation': str(path), **evaluate(report)}, ensure_ascii=False, indent=1))
            return 0
        if a.cmd == 'check':
            emit(evaluate(report), a, store)
            return 0 if report.graph_load_permitted else 2
        if not Path(a.slam_params).is_file():
            raise FileNotFoundError(a.slam_params)
        if report.graph_load_permitted:
            result = ros_restore(report, a)
        else:                                                        # 해시 검증 실패: ROS를 불러오지도 않는다
            def never(copy):
                raise AssertionError('unreachable')
            result = restore.run_graph_restore(report, Path(a.work_dir), never)
        payload = evaluate(report, result)
        emit(payload, a, store)
        if result['verdict'] == restore.VERIFIED:
            return 0
        return 1 if result['verdict'] in (restore.REVIEW, restore.STATE_UNVERIFIED) else 2
    except (OSError, restore.RestoreError, core.CheckpointError, ImportError) as exc:
        print(json.dumps({'ok': False, 'reason': '%s: %s' % (type(exc).__name__, exc)}, ensure_ascii=False))
        return 4


if __name__ == '__main__':
    sys.exit(main())
