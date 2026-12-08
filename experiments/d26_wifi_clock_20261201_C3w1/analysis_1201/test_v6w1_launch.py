"""v6w1 launch의 새 Depth 전송 인자: 기본값이면 v6s1과 같은 명령, 옵션이면 해당 값, 범위 밖은 시작 거부(프로세스는 띄우지 않음).
사용: test_v6w1_launch.py <기존 시험 파일> <v6w1 루트> <v6s1 루트>"""
import importlib.util, sys, unittest
from pathlib import Path
T, W, S = sys.argv.pop(1), sys.argv.pop(1), sys.argv.pop(1)
def load(root, name):
    argv = sys.argv; sys.argv = [T, root]
    spec = importlib.util.spec_from_file_location(name, T); m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m); sys.argv = argv
    return m
tw, ts = load(W, 'tw'), load(S, 'ts')
from launch.utilities import perform_substitutions
def codec_cmd(mod, case, **over):
    for f in (case.d / 'run').iterdir():
        f.unlink()
    acts, ctx = case.actions(**over)
    found = []
    def walk(a):
        for x in a:
            if type(x).__name__ == 'ExecuteProcess':
                c = [perform_substitutions(ctx, s) for s in x.cmd]
                if 'mode:=compress' in c: found.append(c)
            elif hasattr(x, 'get_sub_entities'): walk(x.get_sub_entities())
    walk(acts); return found[0]
class V6w1(tw.Commands):
    def test_default_codec_command_equals_v6s1(self):
        base = ts.Commands('test_gate_params'); base.setUp()
        try:
            a = [x.replace(str(base.d), 'D') for x in codec_cmd(ts, base)]
        finally:
            base.tearDown()
        b = [x.replace(str(self.d), 'D') for x in codec_cmd(tw, self)]
        self.assertEqual(a, b)
        self.assertIn('link_max_hz:=0.00', b); self.assertIn('link_reliable:=true', b); self.assertIn('link_depth:=2', b)
    def test_options(self):
        c = codec_cmd(tw, self, depth_link_hz='5', depth_link_reliable='false', depth_link_depth='1')
        for p in ('link_max_hz:=5.00', 'link_reliable:=false', 'link_depth:=1'):
            self.assertIn(p, c)
    def test_range_refused(self):
        for over in ({'depth_link_hz': '0.5'}, {'depth_link_hz': '31'}, {'depth_link_hz': 'x'}, {'depth_link_depth': '0'}, {'depth_link_reliable': 'maybe'}):
            with self.assertRaisesRegex(RuntimeError, 'EDGE_REAL_REFUSED', msg=str(over)):
                self.check(**over)
if __name__ == '__main__':
    s = unittest.TestSuite([V6w1(n) for n in ('test_default_codec_command_equals_v6s1', 'test_options', 'test_range_refused')])
    sys.exit(0 if unittest.TextTestRunner().run(s).wasSuccessful() else 1)
