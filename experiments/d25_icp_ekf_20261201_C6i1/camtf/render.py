"""장면 확인: 중간값 depth(색)와 robust_central 평면의 5 mm 안 화소(초록), 컬러가 있으면 첫 장. 사용: python3 -s -B render.py runs/floor_fit_r1.json runs/scenes.png"""
import io, json, sqlite3, sys
from pathlib import Path
import numpy as np
from PIL import Image as PI, ImageDraw
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CompressedImage
sys.path.insert(0, str(Path(__file__).parent)); import floor_fit as F
res = json.loads(Path(sys.argv[1]).read_text())
rows = []
for name, folder in F.BAGS.items():
    stack, info, tf, frame, db, *_ = F.load(folder, 30)
    med = F.median_depth(stack); T = F.to_link(tf, frame)
    v, u = np.mgrid[0:med.shape[0], 0:med.shape[1]]; z = med
    P = np.stack(((u - info.k[2]) / info.k[0] * z, (v - info.k[5]) / info.k[4] * z, z), -1) @ T[:3, :3].T + T[:3, 3]
    g = np.nan_to_num((np.clip(med, 0.2, 2.5) - 0.2) / 2.3, nan=1.0)
    img = np.stack((255 * (1 - g), 160 * (1 - g), 255 * g), -1); img[~np.isfinite(med)] = 0
    r = res[name]['robust_central']
    if r:
        d = np.abs(P @ np.array(r['normal']) + r['d'])
        m = (d < 0.005) & np.isfinite(med); img[m] = 0.4 * img[m] + 0.6 * np.array([0, 255, 0])
    a = PI.fromarray(img.astype(np.uint8)).resize((320, 200))
    c = sqlite3.connect('file:%s?mode=ro&immutable=1' % db, uri=True)
    t = {n: i for i, n in c.execute('select id,name from topics')}
    b = PI.new('RGB', (320, 200), (40, 40, 40))
    if '/camera/color/image_raw/compressed' in t:
        row = c.execute('select data from messages where topic_id=? order by timestamp limit 1', (t['/camera/color/image_raw/compressed'],)).fetchone()
        if row:
            b = PI.open(io.BytesIO(bytes(deserialize_message(row[0], CompressedImage).data))).convert('RGB').resize((320, 200))
    c.close()
    line = PI.new('RGB', (640, 214), (0, 0, 0)); line.paste(a, (0, 14)); line.paste(b, (320, 14))
    ImageDraw.Draw(line).text((4, 1), '%s  robust pitch %.2f h %.0f frac %.2f (green=plane<5mm)' % (name, r['pitch'], r['height'] * 1000, r['frac']), fill=(255, 255, 255))
    rows.append(line)
sheet = PI.new('RGB', (1280, 214 * 4), (0, 0, 0))
for i, l in enumerate(rows):
    sheet.paste(l, ((i // 4) * 640, (i % 4) * 214))
sheet.save(sys.argv[2]); print('ok')
