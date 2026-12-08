"""실제 격리 시험 기록(runs_ros, 2026-11-29 17:57–18:21)을 **읽기만** 해서 복구 검증 규칙에 넣는 오프라인 시험.

의미: 실제 slam_toolbox가 만든 파일·로그에 대해 정적 검증과 판정 규칙이 맞게 동작하는지 확인한다.
한계: 새 복구 절차 자체를 실행한 것이 아니다(그 기록은 fix1 체크포인트라 앵커·그래프 기록이 없고, 당시 로드 시험은 이 도구를 쓰지 않았다).
"""
import hashlib
import json
import re
import shutil
import sys
import unittest
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import test_map_checkpoint as fx                                     # noqa: E402

core = fx.core
import map_restore_core as restore                                   # noqa: E402

RUNS = fx.EXP / 'runs_ros'
A = RUNS / 'isoA-fix1-180816' / 'ckpt'
B = RUNS / 'isoB-181643'


def checkpoints(store):
    return sorted(p for p in store.glob('*/ckpt_??????') if p.is_dir())


class RealArtifactTest(unittest.TestCase):
    def test_fix1_checkpoints_are_view_only_without_anchor(self):
        found = checkpoints(A)
        self.assertEqual(len(found), 9)
        for d in found:
            r = restore.static_verify(A, d)
            self.assertEqual(r.status, {'manifest': 'LEGACY_SCHEMA', 'anchor': 'ANCHOR_MISSING', 'raster': 'OK', 'posegraph': 'OK',
                                        'data': 'OK'}, d.name)
            self.assertFalse(r.graph_load_permitted)
        work = fx.tmpdir('replay_work_')
        result = restore.run_graph_restore(r, work, lambda c: self.fail('loader called'))
        self.assertEqual((result['verdict'], list(work.iterdir())), (restore.NOT_ATTEMPTED, []))
        use = restore.usage(r, result, restore.localization_status(r))
        self.assertEqual((use['view_map'], use['mapping_resume'], use['saved_map_navigation']),
                         ('UNTRUSTED_VIEW_ONLY', 'BLOCKED', 'BLOCKED'))

    def test_recorded_truncations_name_the_damaged_file(self):
        for label, bad in (('posegraph_half', 'posegraph'), ('posegraph_minus64', 'posegraph'), ('data_half', 'data'),
                           ('data_minus64', 'data')):
            store = B / 'truncated' / label
            (d,) = checkpoints(store)
            r = restore.static_verify(store, d)
            other = 'data' if bad == 'posegraph' else 'posegraph'
            self.assertEqual((r.status[bad], r.status[other], r.status['raster']), ('SIZE_MISMATCH', 'OK', 'OK'), label)
            self.assertFalse(r.graph_load_permitted)

    def anchored_copy(self, name):
        """실제 저장본의 임시 사본을 /2 형식으로 가공하고 앵커를 만든다(시험 전용 가공. 실제 저장본에는 절대 하지 않는다).
        새 schema 이후의 규칙을 실제 파일 내용으로 시험하기 위해서다."""
        source = A / 'isoS1000000000000000000000000000' / name
        store = fx.tmpdir('replay_store_')
        d = store / source.parent.name / name
        shutil.copytree(source, d)
        m = json.loads((d / 'manifest.json').read_text())
        m['schema'] = core.SCHEMA
        m['pose_graph_observed'] = {'available': False, 'reason': 'TEST_FIXTURE'}
        m['localization_evidence'] = None
        m['integrity']['yaml_origin_error_m'] = 0.0
        m['times']['graph_wait_s'] = 0.0
        fx.write_json(d / 'manifest.json', m)
        raw = (d / 'manifest.json').read_bytes()
        (d.parent / 'anchors').mkdir()
        fx.write_json(d.parent / 'anchors' / (name + '.json'),
                      {'schema': core.ANCHOR_SCHEMA, 'dir': name, 'session': d.parent.name,
                       'manifest_sha256': hashlib.sha256(raw).hexdigest(), 'manifest_bytes': len(raw), 'finished_wall': 0})
        return store, d

    def observation_from_raster(self, r, log):
        classes, res, origin = r.ref
        data = np.where(classes == 1, 100, classes).astype(np.int8)
        grid = core.Grid(classes.shape[1], classes.shape[0], res, tuple(origin), 'map', 1, data.tobytes())
        return restore.Observation(service_returned=True, log_lines=log, grid=grid, input_publishers=0)

    def test_real_good_logs_have_no_error_lines_and_legacy_is_never_verified(self):
        store, d = self.anchored_copy('ckpt_000009')
        r = restore.static_verify(store, d)
        self.assertTrue(r.graph_load_permitted, r.status)
        for name in ('slam_on_pause.log', 'slam_on_stop.log', 'slam_periodic_skewed.log'):
            v = restore.judge(r, self.observation_from_raster(r, (B / name).read_text(errors='replace').splitlines()))
            self.assertEqual((v['verdict'], v['reasons']), (restore.STATE_UNVERIFIED, []), (name, v))

    def test_real_truncation_logs_fail(self):
        store, d = self.anchored_copy('ckpt_000006')
        r = restore.static_verify(store, d)
        metrics = json.loads((B / 'metrics_B.json').read_text())
        for label in ('posegraph_half', 'posegraph_minus64', 'data_half', 'data_minus64'):
            m = metrics['truncated_' + label]
            lines = (B / ('slam_trunc_%s.log' % label)).read_text(errors='replace').splitlines()
            obs = restore.Observation(service_returned=m['service_returned'], returncode=m['slam_rc'], log_lines=lines,
                                      grid=None, input_publishers=0)          # 새 절차는 센서 입력이 없어 지도가 생기지 않는 조건
            v = restore.judge(r, obs)
            self.assertEqual(v['verdict'], restore.FAILED, label)
            self.assertIn('LOAD_ERROR_LOGGED', v['reasons'])
            self.assertIn('NO_MAP_FROM_GRAPH', v['reasons'])
            if label.startswith('data'):
                self.assertTrue({'SLAM_EXITED', 'SERVICE_NO_RESPONSE'} <= set(v['reasons']), v['reasons'])

    def test_real_wrong_map_fails_even_if_logs_were_clean(self):
        """다른 저장본(주행 초기)의 지도를 복구 결과라고 넣으면 칸 대조에서 실패해야 한다."""
        store, d = self.anchored_copy('ckpt_000009')
        other_store, other = self.anchored_copy('ckpt_000002')
        r, wrong = restore.static_verify(store, d), restore.static_verify(other_store, other)
        v = restore.judge(r, self.observation_from_raster(wrong, []))
        self.assertEqual(v['verdict'], restore.FAILED)
        self.assertTrue({'SIZE_MISMATCH', 'ORIGIN_MISMATCH'} & set(v['reasons']) or 'CELL_MISMATCH' in v['reasons'], v['reasons'])

    def test_recorded_runs_unchanged(self):
        """이 시험이 읽는 기록은 그대로다(2026-11-29 체크섬과 대조)."""
        sums = fx.EXP / 'SHA256SUMS_20261129_isolated'
        want = {}
        for line in sums.read_text().splitlines():
            digest, _, rel = line.partition('  ')
            if rel.startswith(('runs_ros/isoA-fix1-180816/ckpt/', 'runs_ros/isoB-181643/')):
                want[rel] = digest
        self.assertGreater(len(want), 50)
        for rel, digest in want.items():
            self.assertEqual(core.sha256_file(fx.EXP / rel), digest, rel)


if __name__ == '__main__':
    unittest.main(verbosity=2)
