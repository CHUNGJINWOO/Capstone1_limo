# Depth lossless codec benchmark

- Data: SYNTHETIC depth (synth_depth.py) + optional synthetic bag frames; not real Astra/DaBai data
- Platform: {'machine': 'x86_64', 'cpu': 'Intel(R) Core(TM) i7-14650HX', 'python': '3.10.12', 'numpy': '1.21.5', 'single_thread': True}
- Level: unit/offline benchmark on laptop x86 (not Jetson)

## synthetic_640x400 (40 frames, [400, 640], invalid 1.6%)

| codec | exact | ratio mean | ratio worst | enc p50/p95/p99/max ms | dec p50/p95/p99/max ms | Mbit/s @15fps | @4Hz |
|---|---|---|---|---|---|---|---|
| raw | True | 1.00 | 1.00 | 0.42/0.42/0.43/0.46 | 0.42/0.44/0.45/0.45 | 61.4 | 16.4 |
| rvl | True | 2.44 | 2.20 | 1.83/1.95/2.13/2.50 | 1.78/1.90/1.93/2.06 | 25.2 | 6.7 |
| png1 | True | 2.22 | 2.00 | 9.75/10.40/10.66/10.78 | 3.63/3.84/3.95/3.98 | 27.7 | 7.4 |
| png3 | True | 2.29 | 2.05 | 14.43/15.11/15.30/15.39 | 3.43/3.66/3.71/3.72 | 26.8 | 7.1 |
| lz4 | True | 1.35 | 1.28 | 1.04/1.19/1.20/1.21 | 0.56/0.60/0.61/0.61 | 45.6 | 12.2 |
| zstd1 | True | 1.70 | 1.54 | 1.59/1.74/1.78/2.00 | 1.00/1.04/1.20/1.29 | 36.2 | 9.7 |
| zstd3 | True | 1.88 | 1.61 | 3.44/3.69/4.64/4.69 | 1.05/1.12/1.39/1.54 | 32.8 | 8.7 |

PointCloud2 XYZ alternative: raw 4096000 B/frame = 492 Mbit/s @15fps; zstd1 ratio 2.43 -> 202 Mbit/s

## synthetic_640x400_noise3x (20 frames, [400, 640], invalid 1.4%)

| codec | exact | ratio mean | ratio worst | enc p50/p95/p99/max ms | dec p50/p95/p99/max ms | Mbit/s @15fps | @4Hz |
|---|---|---|---|---|---|---|---|
| raw | True | 1.00 | 1.00 | 0.42/0.44/0.47/0.49 | 0.41/0.42/0.42/0.43 | 61.4 | 16.4 |
| rvl | True | 2.03 | 1.91 | 2.03/2.13/2.14/2.16 | 1.99/2.08/2.11/2.13 | 30.3 | 8.1 |
| png1 | True | 1.78 | 1.71 | 11.58/12.16/12.31/12.42 | 4.21/4.39/4.45/4.47 | 34.4 | 9.2 |
| png3 | True | 1.82 | 1.74 | 16.47/17.16/17.55/18.01 | 4.02/4.19/4.24/4.24 | 33.7 | 9.0 |
| lz4 | True | 1.19 | 1.16 | 1.01/1.14/1.23/1.23 | 0.51/0.53/0.54/0.54 | 51.7 | 13.8 |
| zstd1 | True | 1.45 | 1.35 | 1.47/1.78/1.91/2.06 | 0.99/1.06/1.12/1.19 | 42.4 | 11.3 |
| zstd3 | True | 1.58 | 1.46 | 3.28/3.88/3.91/3.91 | 1.02/1.05/1.06/1.07 | 38.9 | 10.4 |

PointCloud2 XYZ alternative: raw 4096000 B/frame = 492 Mbit/s @15fps; zstd1 ratio 2.27 -> 216 Mbit/s

## bag_synthetic_320x240 (19 frames, [240, 320], invalid 10.2%)

| codec | exact | ratio mean | ratio worst | enc p50/p95/p99/max ms | dec p50/p95/p99/max ms | Mbit/s @15fps | @4Hz |
|---|---|---|---|---|---|---|---|
| raw | True | 1.00 | 1.00 | 0.12/0.13/0.15/0.16 | 0.12/0.13/0.13/0.14 | 18.4 | 4.9 |
| rvl | True | 2.25 | 2.25 | 0.38/0.41/0.43/0.45 | 0.34/0.35/0.37/0.38 | 8.2 | 2.2 |
| png1 | True | 36.04 | 35.56 | 0.99/1.01/1.03/1.04 | 0.35/0.37/0.38/0.38 | 0.5 | 0.1 |
| png3 | True | 38.48 | 37.64 | 0.99/1.01/1.04/1.05 | 0.34/0.36/0.37/0.38 | 0.5 | 0.1 |
| lz4 | True | 18.15 | 17.79 | 0.15/0.16/0.18/0.19 | 0.13/0.14/0.14/0.14 | 1.0 | 0.3 |
| zstd1 | True | 31.41 | 31.39 | 0.17/0.18/0.22/0.25 | 0.14/0.15/0.16/0.17 | 0.6 | 0.2 |
| zstd3 | True | 31.22 | 31.12 | 0.18/0.19/0.21/0.22 | 0.14/0.15/0.15/0.16 | 0.6 | 0.2 |

PointCloud2 XYZ alternative: raw 1228800 B/frame = 147 Mbit/s @15fps; zstd1 ratio 2.52 -> 58 Mbit/s

