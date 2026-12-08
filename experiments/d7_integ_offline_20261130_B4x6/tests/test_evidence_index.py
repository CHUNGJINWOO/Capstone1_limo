"""[2026-11-30 Claude-03] 근거 색인 도구 시험: 원본이 없거나 비었거나 문구·횟수가 다르거나 정정 기록이 없으면 반드시 불일치로 나와야 한다(원본은 읽기만)."""
import re, shutil, sys, tempfile, unittest
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
import evidence_index as ev


class T(unittest.TestCase):
    def test_real_sources_match(self):
        self.assertEqual([r for r in ev.evaluate() if r[1]], [])

    def test_each_source_and_correction_is_required(self):             # 모든 원본·정정 파일을 하나씩 비우거나 빼 본다
        with tempfile.TemporaryDirectory() as t:
            files = sorted({rel for i in ev.ITEMS for rel, _ in i[6] + i[7]})
            for rel in files:
                (Path(t) / rel).parent.mkdir(parents=True, exist_ok=True); shutil.copyfile(ev.EXP / rel, Path(t) / rel)
            self.assertEqual([r for r in ev.evaluate(exp=t) if r[1]], [])
            for rel in files:
                p = Path(t) / rel; keep = p.read_bytes()
                for mode in ('empty', 'other', 'missing'):
                    if mode == 'missing': p.rename(p.with_name('moved.tmp'))
                    else: p.write_bytes(b'' if mode == 'empty' else b'unrelated text\n')
                    hit = {r[0] for r in ev.evaluate(exp=t) if r[1]}
                    self.assertEqual(hit, {i[0] for i in ev.ITEMS if rel in [x for x, _ in i[6] + i[7]]}, (rel, mode))
                    if mode == 'missing': p.with_name('moved.tmp').rename(p)
                    p.write_bytes(keep)

    def test_refusal_count_must_be_exactly_22(self):
        rel = ev.N + 'w3.console.log'; text = (ev.EXP / rel).read_text(); line = re.search(r'(?m)^PASS R2_viewer_post_refused.*\n', text).group(0)
        item = [i for i in ev.ITEMS if i[0] == 'E13']
        for changed in (text.replace(line, '', 1), text.replace(line, line * 2, 1)):
            with tempfile.TemporaryDirectory() as t:
                p = Path(t) / rel; p.parent.mkdir(parents=True); p.write_text(changed)
                self.assertTrue(ev.evaluate(item, t)[0][1])

    def test_mismatch_is_visible_and_corrected_results_not_supported(self):
        md = ev.render([(i[0], ['x'] if i[0] == 'E03' else [], {}) for i in ev.ITEMS])
        self.assertIn('| E03 | Edge·Central 동시 수집(full) | **SOURCE_MISMATCH** |', md)
        st = {i[0]: i[2] for i in ev.ITEMS}
        self.assertEqual((st['E01'], st['E02'], st['E06'], st['E11'], st['E14']), ('FAIL', 'NOT_REPRODUCED', 'UNCERTAIN', 'FAIL', 'LIMITED'))
        self.assertTrue(all(i[7] for i in ev.ITEMS if i[0] in ('E06', 'E11', 'E14')))
        self.assertTrue(all(i[5].strip() for i in ev.ITEMS))             # 한계가 비어 있는 항목은 없다
        self.assertNotIn('SUPPORTED', {o[1] for o in ev.OPEN})


if __name__ == '__main__':
    unittest.main(verbosity=1)
