"""배포 Agent(localization_worker)의 AMCL_KEYS 를 그대로 params 파일로 쓴다. 사용: amcl_params.py <저장소> <출력>"""
import ast, sys
root, out = sys.argv[1:3]
src = open(root + '/experiments/d31_final_integration_20261204_F1n0/app/fleet_control/agent/limo_robot_agent/limo_robot_agent/localization_worker.py').read()
node = next(n for n in ast.parse(src).body if isinstance(n, ast.Assign) and getattr(n.targets[0], 'id', '') == 'AMCL_KEYS')
keys = {k.arg: ast.literal_eval(k.value) for k in node.value.keywords}
lines = ['amcl:', '  ros__parameters:', '    use_sim_time: true']
lines += ['    %s: %s' % (k, str(v).lower() if isinstance(v, bool) else (repr(v) if isinstance(v, str) else v)) for k, v in keys.items()]
open(out, 'x').write('\n'.join(lines).replace("'", '"') + '\n')
