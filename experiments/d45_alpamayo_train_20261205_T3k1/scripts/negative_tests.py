"""[d45] 잘못된 입력을 공식 prepare/Dataset이 거부하는지(음성 시험). 원본은 건드리지 않고 임시 복사본을 망가뜨린다.
사용: python negative_tests.py <lerobot/val> <prepared/val> <빈 임시 폴더> <출력.json>"""
import json, shutil, subprocess, sys
from pathlib import Path
import numpy as np, pyarrow as pa, pyarrow.parquet as pq
from alpamayo2edge_robotics_sft.dataset import PreparedEpisodes

src, prepared, tmp, out = map(Path, sys.argv[1:5])
DATA = 'data/chunk-000/file-000.parquet'

def edit(name, column, change):
    def apply(d):
        t = pq.read_table(d / DATA); v = t[column].to_pylist(); change(v)
        i = t.schema.get_field_index(column)
        pq.write_table(t.set_column(i, column, pa.array(v, t.schema.field(i).type)), d / DATA)
    return name, apply

def nan(v): v[3][0] = float('nan')
def gap(v): v[4] = 9
def two_tasks(v): v[1] = (v[1] + 1) % 3
def bad_image(v): v[2] = {'bytes': b'not an image', 'path': 'x.png'}
def bad_time(v): v[2] = 77.0
cases = [edit('nan_action', 'action', nan), edit('frame_index_gap', 'frame_index', gap), edit('two_tasks_in_episode', 'task_index', two_tasks),
         edit('broken_image', 'observation.images.front', bad_image), edit('timestamp_mismatch', 'timestamp', bad_time)]
results = {}
for name, apply in cases:
    d = tmp / name; shutil.copytree(src, d); apply(d)
    p = subprocess.run([sys.executable, '-m', 'alpamayo2edge_robotics_sft.prepare', '--dataset', str(d), '--out', str(tmp / f'{name}_out'),
                        '--camera', 'observation.images.front', '--workers', '1'], capture_output=True, text=True, timeout=120)
    results[name] = {'rejected': p.returncode != 0, 'message': (p.stderr.strip().splitlines() or [''])[-1][:250], 'output_left': (tmp / f'{name}_out').exists()}
# Dataset 재시작: 두 번 열어 모든 표본이 같은지
a, b = PreparedEpisodes(prepared, 0), PreparedEpisodes(prepared, 0)
results['reopen_identical'] = len(a) == len(b) and all(np.array_equal(a[i]['waypoints'], b[i]['waypoints']) and a[i]['frame_indices'] == b[i]['frame_indices']
                                                       and all(np.array_equal(x, y) for x, y in zip(a[i]['frames'], b[i]['frames'])) for i in range(0, len(a), 5))
# 준비 폴더 손상: manifest 행 수 불일치
d = tmp / 'prepared_bad'; shutil.copytree(prepared, d)
m = json.loads((d / 'manifest.json').read_text()); m['rows'] += 1; (d / 'manifest.json').write_text(json.dumps(m))
try:
    PreparedEpisodes(d, 0); results['manifest_mismatch'] = {'rejected': False}
except ValueError as e:
    results['manifest_mismatch'] = {'rejected': True, 'message': str(e)[:200]}
out.write_text(json.dumps(results, indent=1))
print(json.dumps(results, indent=1))
