| 분류 | 후보 | 시나리오 | 상한 이탈(ok 중) | 상한 이탈(전체) | 가림 합계 s | 가림 최장 s | unsafe 합계 s | unsafe 최장 s |
|---|---|---|---|---|---|---|---|---|
| fault | interval | 43 | 454 | 1528 | 0.0 | 0.0 | 45.4 | 0.3 |
| fault | interval2 | 43 | 391 | 1311 | 0.0 | 0.0 | 39.1 | 0.2 |
| fault | latest | 43 | 246 | 1353 | 0.0 | 0.0 | 24.6 | 0.1 |
| fault | rfc8 | 43 | 8732 | 16299 | 306.4 | 3.3 | 413.6 | 3.6 |
| healthy | interval | 19 | 0 | 0 | 0.0 | 0.0 | 0.0 | 0.0 |
| healthy | interval2 | 19 | 0 | 0 | 0.0 | 0.0 | 0.0 | 0.0 |
| healthy | latest | 19 | 0 | 0 | 0.0 | 0.0 | 0.0 | 0.0 |
| healthy | rfc8 | 19 | 0 | 0 | 0.0 | 0.0 | 0.0 | 0.0 |
| violation | interval | 9 | 3377 | 4671 | 13.5 | 2.7 | 26.5 | 3.1 |
| violation | interval2 | 9 | 5986 | 8252 | 4.4 | 0.3 | 17.4 | 0.6 |
| violation | latest | 9 | 310 | 422 | 0.0 | 0.0 | 6.4 | 0.3 |
| violation | rfc8 | 9 | 9598 | 12833 | 161.6 | 3.3 | 199.9 | 3.7 |

| 정상 시나리오 | 후보 | 정상 도달(seed) | 첫 정상 s(p50) | 소비 측 정상 비율 | 감시기 정상 비율 | 래치(seed) |
|---|---|---|---|---|---|---|
| normal | latest | 40/40 | 0.1 | 1.00 | 1.00 | 0 |
| normal | rfc8 | 40/40 | 0.1 | 1.00 | 1.00 | 0 |
| normal | interval | 40/40 | 1.6 | 0.97 | 0.97 | 0 |
| d5 | latest | 40/40 | 0.1 | 1.00 | 1.00 | 0 |
| d5 | rfc8 | 40/40 | 0.1 | 1.00 | 1.00 | 0 |
| d5 | interval | 40/40 | 1.6 | 0.97 | 0.97 | 0 |
| d15 | latest | 40/40 | 0.2 | 0.80 | 0.88 | 15 |
| d15 | rfc8 | 40/40 | 0.2 | 0.87 | 0.88 | 13 |
| d15 | interval | 40/40 | 1.7 | 0.84 | 0.84 | 13 |
| d25 | latest | 0/40 | None | 0.00 | 0.00 | 0 |
| d25 | rfc8 | 0/40 | None | 0.00 | 0.00 | 0 |
| d25 | interval | 0/40 | None | 0.00 | 0.00 | 0 |
| d45 | latest | 0/40 | None | 0.00 | 0.00 | 0 |
| d45 | rfc8 | 0/40 | None | 0.00 | 0.00 | 0 |
| d45 | interval | 0/40 | None | 0.00 | 0.00 | 0 |
| jitter12 | latest | 40/40 | 0.1 | 0.03 | 0.75 | 40 |
| jitter12 | rfc8 | 40/40 | 0.1 | 0.71 | 0.98 | 18 |
| jitter12 | interval | 40/40 | 1.6 | 0.97 | 0.97 | 0 |
| jitter30 | latest | 40/40 | 2.6 | 0.01 | 0.12 | 40 |
| jitter30 | rfc8 | 40/40 | 2.6 | 0.10 | 0.55 | 40 |
| jitter30 | interval | 40/40 | 1.7 | 0.23 | 0.87 | 40 |
| asym | latest | 0/40 | None | 0.00 | 0.00 | 0 |
| asym | rfc8 | 0/40 | None | 0.00 | 0.00 | 0 |
| asym | interval | 0/40 | None | 0.00 | 0.00 | 0 |
| asym_rev | latest | 0/40 | None | 0.00 | 0.00 | 0 |
| asym_rev | rfc8 | 0/40 | None | 0.00 | 0.00 | 0 |
| asym_rev | interval | 0/40 | None | 0.00 | 0.00 | 0 |
| spike | latest | 40/40 | 0.1 | 0.13 | 0.94 | 40 |
| spike | rfc8 | 40/40 | 0.1 | 1.00 | 1.00 | 0 |
| spike | interval | 40/40 | 1.6 | 0.97 | 0.97 | 0 |
| congest | latest | 40/40 | 3.1 | 0.01 | 0.25 | 40 |
| congest | rfc8 | 40/40 | 3.1 | 0.19 | 0.81 | 40 |
| congest | interval | 40/40 | 3.1 | 0.18 | 0.80 | 40 |
| saturated | latest | 0/40 | None | 0.00 | 0.00 | 0 |
| saturated | rfc8 | 0/40 | None | 0.00 | 0.00 | 0 |
| saturated | interval | 0/40 | None | 0.00 | 0.00 | 0 |
| switch | latest | 40/40 | 0.1 | 0.38 | 0.84 | 40 |
| switch | rfc8 | 40/40 | 0.1 | 0.69 | 0.99 | 23 |
| switch | interval | 40/40 | 1.6 | 0.72 | 0.97 | 16 |
| loss20 | latest | 40/40 | 0.6 | 0.57 | 0.98 | 28 |
| loss20 | rfc8 | 40/40 | 0.6 | 0.57 | 0.98 | 28 |
| loss20 | interval | 40/40 | 2.6 | 0.59 | 0.94 | 26 |
| reorder | latest | 40/40 | 0.6 | 0.01 | 0.58 | 40 |
| reorder | rfc8 | 40/40 | 0.6 | 0.81 | 0.99 | 14 |
| reorder | interval | 40/40 | 1.9 | 0.97 | 0.97 | 1 |
| near15_normal | latest | 40/40 | 0.1 | 0.97 | 1.00 | 7 |
| near15_normal | rfc8 | 40/40 | 0.1 | 1.00 | 1.00 | 0 |
| near15_normal | interval | 40/40 | 1.6 | 0.97 | 0.97 | 0 |
| near15_jitter12 | latest | 40/40 | 2.6 | 0.01 | 0.15 | 40 |
| near15_jitter12 | rfc8 | 40/40 | 3.1 | 0.06 | 0.40 | 40 |
| near15_jitter12 | interval | 40/40 | 2.6 | 0.11 | 0.60 | 40 |
| near15_congest | latest | 40/40 | 3.1 | 0.01 | 0.29 | 40 |
| near15_congest | rfc8 | 40/40 | 3.1 | 0.20 | 0.84 | 40 |
| near15_congest | interval | 40/40 | 3.1 | 0.20 | 0.83 | 40 |
| replay_normal | latest | 40/40 | 0.1 | 1.00 | 1.00 | 0 |
| replay_normal | rfc8 | 40/40 | 0.1 | 1.00 | 1.00 | 0 |
| replay_normal | interval | 40/40 | 1.6 | 0.97 | 0.97 | 0 |
| normal | interval2 | 40/40 | 1.1 | 0.98 | 0.98 | 0 |
| d5 | interval2 | 40/40 | 1.1 | 0.98 | 0.98 | 0 |
| d15 | interval2 | 40/40 | 1.2 | 0.84 | 0.85 | 13 |
| d25 | interval2 | 0/40 | None | 0.00 | 0.00 | 0 |
| d45 | interval2 | 0/40 | None | 0.00 | 0.00 | 0 |
| jitter12 | interval2 | 40/40 | 1.1 | 0.76 | 0.97 | 18 |
| jitter30 | interval2 | 40/40 | 1.7 | 0.04 | 0.59 | 40 |
| asym | interval2 | 0/40 | None | 0.00 | 0.00 | 0 |
| asym_rev | interval2 | 0/40 | None | 0.00 | 0.00 | 0 |
| spike | interval2 | 40/40 | 1.1 | 0.98 | 0.98 | 0 |
| congest | interval2 | 40/40 | 3.1 | 0.06 | 0.56 | 40 |
| saturated | interval2 | 0/40 | None | 0.00 | 0.00 | 0 |
| switch | interval2 | 40/40 | 1.1 | 0.62 | 0.97 | 26 |
| loss20 | interval2 | 40/40 | 1.6 | 0.58 | 0.95 | 27 |
| reorder | interval2 | 40/40 | 1.3 | 0.38 | 0.96 | 37 |
| near15_normal | interval2 | 40/40 | 1.1 | 0.98 | 0.98 | 0 |
| near15_jitter12 | interval2 | 40/40 | 2.6 | 0.04 | 0.41 | 40 |
| near15_congest | interval2 | 40/40 | 3.1 | 0.06 | 0.60 | 40 |
| replay_normal | interval2 | 40/40 | 1.1 | 0.98 | 0.98 | 0 |
