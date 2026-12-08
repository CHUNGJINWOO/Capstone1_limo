#!/usr/bin/env python3
"""[노트북] 녹화 도구 시험. 카메라·ROS·LIMO 없이 가짜 JPEG 와 가짜 launch.log 를 쓴다. 실제 UVC 장치 경로는 시험하지 못한다."""
import io
import json
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import limo_cam_record as rec      # noqa: E402
import mjpeg_to_mp4 as conv        # noqa: E402

PY = [sys.executable, '-B']


def guard_line(t, age):
    return '[limo_base-7] [INFO] [%.9f] [limo_base]: GUARD_STATE verdict=1 expected=1 same=1 fb=1 v0=0.000 stamp_age_ms=%.1f\n' % (t, age)


class Record(unittest.TestCase):
    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp())
        self.jpeg = self.tmp / 'f.jpg'
        from PIL import Image
        Image.new('RGB', (640, 480), (40, 90, 160)).save(self.jpeg, 'JPEG')
        self.log = self.tmp / 'launch.log'

    def tearDown(self):
        shutil.rmtree(self.tmp, ignore_errors=True)

    def write_log(self, age, n=20):
        now = time.time()
        self.log.write_text(''.join(guard_line(now - (n - i) * 0.5, age) for i in range(n)))

    def run_rec(self, *extra, name='o'):
        return subprocess.Popen(PY + [str(HERE / 'limo_cam_record.py'), str(self.tmp / name), '--fake', str(self.jpeg), '--min-free-gb', '0.1',
                                      '--max-temp', '999', *extra], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)

    def session(self, name='o'):
        return json.loads((self.tmp / name / 'session.json').read_text())

    def test_records_and_stops_on_signal(self):
        self.write_log(0.4)
        p = self.run_rec('--guard-log', str(self.log), '--segment-min', '0.02')
        time.sleep(3)
        p.send_signal(signal.SIGTERM)
        out = p.communicate(timeout=20)[0]
        s = self.session()
        self.assertEqual((p.returncode, s['stop_reason']), (0, 'signal'), out)
        self.assertGreater(s['frames'], 25)
        self.assertGreaterEqual(len(list((self.tmp / 'o').glob('seg*.mjpeg'))), 2)
        total = sum(f.stat().st_size for f in (self.tmp / 'o').glob('seg*.mjpeg'))
        self.assertEqual(total, s['bytes'])

    def test_not_started_when_guard_age_already_bad_or_missing(self):
        self.write_log(180.0)
        p = self.run_rec('--guard-log', str(self.log))
        p.communicate(timeout=20)
        self.assertEqual(p.returncode, 4)
        self.assertIn('guard_age_already_bad', self.session()['stop_reason'])
        self.log.write_text('no guard lines here\n')
        p = self.run_rec('--guard-log', str(self.log), name='o2')
        p.communicate(timeout=20)
        self.assertEqual(p.returncode, 4)
        self.assertIn('guard_lines_missing', self.session('o2')['stop_reason'])
        self.assertEqual(list((self.tmp / 'o2').glob('seg*')), [])

    def test_stops_when_guard_age_turns_bad(self):
        self.write_log(0.4)
        p = self.run_rec('--guard-log', str(self.log), '--max-min', '1')
        time.sleep(1.5)
        with open(self.log, 'a') as handle:
            for _ in range(4):
                handle.write(guard_line(time.time(), 180.3))
        out = p.communicate(timeout=20)[0]
        self.assertEqual(p.returncode, 6, out)
        self.assertIn('guard_age', self.session()['stop_reason'])

    def test_not_jpeg_and_low_disk(self):
        self.jpeg.write_bytes(b'not a picture' * 100)
        p = self.run_rec('--no-guard')
        p.communicate(timeout=30)
        self.assertEqual(p.returncode, 6)
        self.assertIn('not_mjpeg', self.session()['stop_reason'])
        p = self.run_rec('--no-guard', '--min-free-gb', '1000000', name='o2')
        p.communicate(timeout=20)
        self.assertEqual(p.returncode, 3)

    def test_guard_argument_required_and_folder_not_overwritten(self):
        r = subprocess.run(PY + [str(HERE / 'limo_cam_record.py'), str(self.tmp / 'x')], capture_output=True, text=True)
        self.assertNotEqual(r.returncode, 0)
        self.assertFalse((self.tmp / 'x').exists())
        (self.tmp / 'o').mkdir()
        p = self.run_rec('--no-guard')
        self.assertNotEqual(p.wait(timeout=20), 0)
        p.stdout.close()

    def test_timeline_keeps_real_duration(self):
        rows = [(100.0, 0, 0), (100.1, 0, 0), (101.0, 0, 0), (102.0, 0, 0)]          # 중간에 빈 시간
        picks = list(conv.timeline(rows, 10))
        self.assertEqual(len(picks), 21)                                             # 2.0 s + 마지막 칸
        self.assertEqual((picks[0], picks[5], picks[10], picks[20]), (0, 1, 2, 3))

    def test_convert_to_mp4_with_clock_offset(self):
        p = self.run_rec('--no-guard', '--max-min', '0.05')
        p.communicate(timeout=30)
        r = subprocess.run(PY + [str(HERE / 'mjpeg_to_mp4.py'), str(self.tmp / 'o'), str(self.tmp / 'v'), '--offset', '2.5'],
                           capture_output=True, text=True, timeout=120)
        self.assertEqual(r.returncode, 0, r.stderr)
        report = json.loads((self.tmp / 'v/videos.json').read_text())
        video = report['videos'][0]
        s = self.session()
        self.assertAlmostEqual(video['duration_s'], s['stop_epoch'] - s['start_epoch'], delta=0.6)
        self.assertAlmostEqual(video['start_epoch_laptop'], s['start_epoch'] - 2.5, delta=0.6)
        found = subprocess.run(['gst-discoverer-1.0', str(self.tmp / 'v' / video['file'])], capture_output=True, text=True, timeout=60).stdout
        self.assertIn('H.264', found)

    def test_ab_report_separates_windows_and_flags_empty(self):
        run = self.tmp / 'run'
        run.mkdir()
        lines = [guard_line(1000000000 + i, 180.2 if i >= 200 else 0.5) for i in range(300)]
        (run / 'launch.log').write_text(''.join(lines))
        (run / 'session.json').write_text(json.dumps({'start_epoch': 1000000200, 'stop_epoch': 1000000299, 'stop_reason': 'signal'}))
        r = subprocess.run(PY + [str(HERE / 'check_ab.py'), str(run), str(run / 'session.json')], capture_output=True, text=True)
        out = json.loads(r.stdout)
        self.assertEqual(out['recording_on']['bad_ge_70ms'], 100)
        self.assertEqual(out['recording_off']['bad_ge_70ms'], 0)
        (run / 'session.json').write_text(json.dumps({'start_epoch': 1, 'stop_epoch': 2}))
        r = subprocess.run(PY + [str(HERE / 'check_ab.py'), str(run), str(run / 'session.json')], capture_output=True, text=True)
        self.assertEqual(json.loads(r.stdout)['insufficient_data'], ['recording_on'])

    def test_guard_pattern_matches_field_log(self):
        line = (b'[limo_base-7] \x1b[0m[INFO] [1796347412.543601042] [limo_base]: GUARD_STATE verdict=1 expected=1 same=1 fb=1 v0=0.000 stamp_age_ms=0.6\x1b[0m')
        self.assertEqual(rec.GUARD.search(line).group(2), b'0.6')

    def test_clock_local(self):
        r = subprocess.run(PY + [str(HERE / 'clock.py'), '--local-test'], capture_output=True, text=True, timeout=30)
        out = json.loads(r.stdout)
        self.assertLess(abs(out['offset_s']), 0.02, out)


if __name__ == '__main__':
    unittest.main()
