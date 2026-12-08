#!/usr/bin/env python3
"""[Claude-06 사본: 환경변수 EQ_EXTRA(JSON)를 양쪽에 더해 비교, 그때는 양성 대조 생략] [Claude-04] d5_central → central_replay의 setup()을 실제 launch 객체로 만들어 노드·명령·매개변수·remap과 run_dir에 쓰는 파일을
직렬화한다. v87 원본 사본과 후보 사본(둘 다 임시 폴더로 복사)을 비교한다. 프로세스는 시작하지 않는다. require_isolation만 우회한다.
사용: source /opt/ros/humble + capstone_ws overlay 뒤  python3 -B launch_equiv.py <v87 candidate 폴더> <후보 candidate 폴더> <임시 폴더>"""
import os
import difflib, hashlib, importlib.util, json, shutil, sys
from pathlib import Path

from launch import LaunchContext
from launch.substitution import Substitution

REPO = Path('/home/USER_NAME/school/2026-2/Capstone1_limo')
SKIP = ('logger', 'future', 'process_event', 'completed', 'executed', 'sigterm', 'sigkill', 'respawn_', 'shutdown', 'action_name',
        'event_handlers', '_Action__condition', 'subprocess', 'protocol', 'transport', 'log_', 'is_node_name_fully', '_Node__final',
        '_Node__expanded', '_Node__ros_log', '__stdout', '__stderr', '_ExecuteLocal__output_')


def load(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    m = importlib.util.module_from_spec(spec)
    sys.path.insert(0, str(path.parent))
    spec.loader.exec_module(m)
    return m


def conv(x, ctx, depth=0):
    if depth > 12:
        return '...'
    if type(x).__name__ == 'LocalSubstitution':          # 실행 시점에 채워지는 값은 식 그대로 비교한다
        return '<local:%s>' % x.expression
    if isinstance(x, Substitution):
        return x.perform(ctx)
    if x is None or isinstance(x, (bool, int, float, str)):
        return x
    if isinstance(x, Path):
        return str(x)
    if isinstance(x, dict):
        return {str(conv(k, ctx, depth + 1)): conv(v, ctx, depth + 1) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [conv(v, ctx, depth + 1) for v in x]
    if hasattr(x, '__dict__'):
        body = {k: conv(v, ctx, depth + 1) for k, v in sorted(vars(x).items()) if not any(s in k for s in SKIP) and not callable(v)}
        return {'<%s>' % type(x).__name__: body}
    return '<%s>' % type(x).__name__


def run(tree, work, mode, extra, tag):
    out = []
    rundir = tree / 'central/runs' / ('eq_' + tag)
    rundir.mkdir(parents=True)
    central = load(tree / 'launch/d5_central.launch.py', 'd5c_' + tag)
    ld = central.generate_launch_description()
    ctx = LaunchContext()
    for e in ld.entities:
        if type(e).__name__ == 'DeclareLaunchArgument':
            ctx.launch_configurations[e.name] = ''.join(s.perform(ctx) for s in e.default_value)
    values = {'ipc': '/tmp/x', 'mode': mode, 'safety_profile': 'real_no_drive', 'nav2': 'true', 'explore': 'false', 'depth': 'true',
              'supervision': 'true', 'require_safety_status': 'true', 'clock_sync': 'true', 'run_dir': str(rundir), 'nav_profile': 'o6',
              'decoder_executable': '/bin/true', 'scan_core': str(REPO / 'experiments/overnight_integration_20261127_N9k3/deployed_reconstruct/src/limo_capstone/limo_capstone/scan_normalizer_core.py'),
              'capstone_config': str(REPO / 'capstone_ws/src/limo_capstone/config'), 'tf_audit_executable': '/bin/true', **extra}
    ctx.launch_configurations.update(values)
    ctx.extend_locals({'ros_specific_arguments': []})
    actions = central.setup(ctx)
    includes = []
    for a in actions:
        loc = ''
        if type(a).__name__ == 'IncludeLaunchDescription':
            raw = a.launch_description_source._LaunchDescriptionSource__location
            loc = ''.join(x.perform(ctx) for x in raw) if isinstance(raw, (list, tuple)) else str(raw)
        if loc.endswith('central_replay.launch.py'):
            replay = load(tree / 'central/central_replay.launch.py', 'cr_' + tag)
            replay.require_isolation = lambda: None
            import os
            os.environ['FASTRTPS_DEFAULT_PROFILES_FILE'] = str(tree / 'central/fastdds_shm_local.xml')      # 실차 순서의 D3_DDS_PROFILE=shm_local
            sub = LaunchContext()
            sub.extend_locals({'ros_specific_arguments': []})
            for e in replay.generate_launch_description().entities:
                if type(e).__name__ == 'DeclareLaunchArgument':
                    sub.launch_configurations[e.name] = ''.join(s.perform(sub) for s in e.default_value)
            passed = {conv(k, ctx): conv(v, ctx) for k, v in a.launch_arguments}
            sub.launch_configurations.update(passed)
            includes.append(passed)
            out.append(['central_replay', [conv(x, sub) for x in replay.setup(sub)]])
        else:
            out.append(conv(a, ctx))
    files = {str(f.relative_to(rundir)): f.read_text() for f in sorted(rundir.rglob('*')) if f.is_file()}
    text = json.dumps({'actions': out, 'files': files}, ensure_ascii=False, indent=1, sort_keys=True)
    text = text.replace(str(tree), '<TREE>').replace('eq_' + tag, '<RUN>')
    import re
    text = re.sub(r'(d5c|cr)_[a-z0-9]+', r'\1_X', text)
    text = re.sub(r' object at 0x[0-9a-f]+', '', text)
    assert includes, 'central_replay를 펼치지 못함'
    return text, includes


orig, cand, work = Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[3])
work.mkdir(parents=True)
shutil.copytree(orig, work / 'orig', ignore=shutil.ignore_patterns('__pycache__', 'runs'))
shutil.copytree(cand, work / 'cand', ignore=shutil.ignore_patterns('__pycache__', 'runs'))
ok = True
for i, (mode, extra) in enumerate([('distributed_mapping_locked', {}), ('distributed_mapping_locked', {'explore': 'true'}),
                                   ('gazebo_distributed', {'safety_profile': 'gazebo', 'explore': 'true'})]):
    extra = {**extra, **json.loads(os.environ.get('EQ_EXTRA', '{}'))}
    try:
        a, ia = run(work / 'orig', work, mode, extra, 'o%d' % i)
        b, ib = run(work / 'cand', work, mode, extra, 'c%d' % i)
    except Exception as exc:
        import traceback; traceback.print_exc(limit=-4); print(mode, extra, 'ERROR', type(exc).__name__, exc); ok = False; continue
    diff = [l for l in difflib.unified_diff(a.splitlines(), b.splitlines(), lineterm='', n=0) if not l.startswith(('---', '+++', '@@'))]
    added = {k: v for k, v in ib[0].items() if ia[0].get(k) != v} if ia else {}
    same = not diff and set(added) <= {'ekf', 'ekf_inputs', 'run_dir'}
    ok &= same
    print('%-28s %-40s ekf=false → 노드·명령·매개변수·remap·생성 파일 %s (직렬화 %d줄, ekf 문자열 %d) include 인자 차이 %s'
          % (mode, extra, 'SAME' if same else 'DIFF', a.count('\n'), b.count('ekf_'), sorted(added)))
    for l in diff[:20]:
        print('   ', l[:200])
    if i == 0 and 'EQ_EXTRA' not in os.environ:
        c, _ = run(work / 'cand', work, mode, {**extra, 'ekf': 'true'}, 't0')
        d = [l for l in difflib.unified_diff(b.splitlines(), c.splitlines(), lineterm='', n=0) if not l.startswith(('---', '+++', '@@'))]
        (work / 'ekf_true.diff').write_text('\n'.join(d))
        print('양성 대조: ekf=true에서 달라지는 줄 %d (ekf_node %s, 어댑터 %s, --ekf %s, 게이트 remap %s)'
              % (len(d), any('ekf_node' in l for l in d), any('ekf_input_adapter' in l for l in d), any('"--ekf"' in l for l in d), any('/d5/icp_odom' in l for l in d)))
        ok &= bool(d)
print('RESULT', 'PASS' if ok else 'FAIL')
