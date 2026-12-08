## 표 1 — Depth 프레임 손실 원인 분석 (E1 크기 스윕, E2 Reliable, E3 패킷 구성 반대 시험)

| 시험 | RMW | 코덱(크기 KB) | QoS | 링크 손실 | Depth 손실 % | 모형 예측 손실 % (조각 n) | 사용가능 % | Depth Age p99 ms | 제어 Age p99/max ms | IP 조각 패킷 / 단편화 데이터그램 / 조각수 p50 | 수신 IP 재조립 OK/실패 | UDP 수신버퍼 오류 | netem 드롭/전송 패킷 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| E1 | fastrtps | zstd3(60) | BestEffort | none | 0.0 | 0 (n=42) | 100.0 | 4.72 | 1.5/1.87 | 9536 / 227 / 42 | 225/0 | 0 | 0/0 |
| E1 | fastrtps | zstd3(60) | BestEffort | loss0.5 | 15.24 | 19 (n=42) | 84.76 | 5.65 | 112.84/261.98 | 9504 / 227 / 42 | 192/0 | 0 | 44/12105 |
| E1 | fastrtps | zstd3(60) | BestEffort | loss2 | 87.62 | 57 (n=42) | 12.38 | 4.86 | 411.67/461.6 | 9339 / 232 / 41 | 33/6152 | 0 | 256/11931 |
| E1 | fastrtps | rvl(89) | BestEffort | none | 0.0 | 0 (n=62) | 100.0 | 5.68 | 1.6/1.83 | 14136 / 452 / 19 | 450/0 | 0 | 0/0 |
| E1 | fastrtps | rvl(89) | BestEffort | loss0.5 | 47.14 | 27 (n=62) | 52.86 | 6.06 | 212.08/311.7 | 14070 / 452 / 19 | 290/3364 | 0 | 93/16667 |
| E1 | fastrtps | rvl(89) | BestEffort | loss2 | 94.76 | 71 (n=62) | 5.24 | 6.08 | 301.93/451.08 | 13885 / 462 / 19 | 63/10269 | 0 | 339/16451 |
| E1 | fastrtps | lz4(106) | BestEffort | none | 0.0 | 0 (n=74) | 100.0 | 4.8 | 1.79/1.82 | 16776 / 452 / 32 | 450/0 | 0 | 0/0 |
| E1 | fastrtps | lz4(106) | BestEffort | loss0.5 | 48.57 | 31 (n=74) | 51.43 | 5.07 | 112.17/161.99 | 16678 / 456 / 31 | 279/4588 | 0 | 112/19277 |
| E1 | fastrtps | lz4(106) | BestEffort | loss2 | 91.9 | 78 (n=74) | 8.1 | 4.32 | 262.72/362.07 | 16466 / 455 / 31 | 68/12172 | 0 | 373/19060 |
| E1 | fastrtps | raw(500) | BestEffort | none | 0.95 | 0 (n=346) | 99.05 | 3.86 | 2.43/3.1 | 46786 / 1799 / 20 | 1800/0 | 5 | 0/0 |
| E1 | fastrtps | raw(500) | BestEffort | loss0.5 | 99.52 | 82 (n=346) | 0.48 | 1.82 | 2.54/61.45 | 48417 / 1798 / 21 | 168/69602 | 0 | 393/81404 |
| E1 | fastrtps | raw(500) | BestEffort | loss2 | None | 100 (n=346) | None | None | 412.08/461.77 | 46864 / 1813 / 21 | 28/74611 | 0 | 1621/80267 |
| E1 | fastrtps_tuned | zstd3(60) | BestEffort | none | 0.0 | 0 (n=42) | 100.0 | 5.59 | 1.84/2.23 | 9530 / 227 / 42 | 225/0 | 0 | 0/0 |
| E1 | fastrtps_tuned | zstd3(60) | BestEffort | loss0.5 | 14.76 | 19 (n=42) | 85.24 | 5.79 | 1.77/19.15 | 9495 / 227 / 42 | 192/0 | 0 | 62/12526 |
| E1 | fastrtps_tuned | zstd3(60) | BestEffort | loss2 | 81.9 | 57 (n=42) | 18.1 | 5.18 | 67.66/78.59 | 9354 / 227 / 42 | 44/5660 | 0 | 238/12360 |
| E1 | fastrtps_tuned | rvl(89) | BestEffort | none | 0.0 | 0 (n=62) | 100.0 | 5.98 | 1.5/1.85 | 14144 / 452 / 19 | 450/0 | 0 | 0/0 |
| E1 | fastrtps_tuned | rvl(89) | BestEffort | loss0.5 | 49.05 | 27 (n=62) | 50.95 | 5.61 | 1.88/25.95 | 14067 / 452 / 19 | 281/3567 | 0 | 101/17063 |
| E1 | fastrtps_tuned | rvl(89) | BestEffort | loss2 | 94.29 | 71 (n=62) | 5.71 | 5.33 | 25.17/72.69 | 13886 / 467 / 19 | 65/10221 | 0 | 349/16869 |
| E1 | fastrtps_tuned | lz4(106) | BestEffort | none | 0.0 | 0 (n=74) | 100.0 | 5.27 | 1.67/1.9 | 16779 / 452 / 32 | 450/0 | 0 | 0/0 |
| E1 | fastrtps_tuned | lz4(106) | BestEffort | loss0.5 | 68.57 | 31 (n=74) | 31.43 | 5.26 | 1.81/30.17 | 16698 / 452 / 32 | 188/7913 | 0 | 112/19691 |
| E1 | fastrtps_tuned | lz4(106) | BestEffort | loss2 | 98.57 | 78 (n=74) | 1.43 | 4.1 | 63.42/78.68 | 16458 / 462 / 31 | 33/13460 | 0 | 403/19457 |
| E1 | fastrtps_tuned | raw(500) | BestEffort | none | 1.43 | 0 (n=346) | 98.57 | 4.56 | 3.03/4.05 | 46916 / 1796 / 20 | 1800/0 | 4 | 0/0 |
| E1 | fastrtps_tuned | raw(500) | BestEffort | loss0.5 | 99.05 | 82 (n=346) | 0.95 | 3.28 | 2.44/3.32 | 48430 / 1798 / 21 | 173/69361 | 1 | 419/81841 |
| E1 | fastrtps_tuned | raw(500) | BestEffort | loss2 | None | 100 (n=346) | None | None | 116.17/173.91 | 47295 / 1813 / 21 | 38/74137 | 0 | 1656/80635 |
| E2rel | fastrtps | zstd3(60) | Reliable | loss0.5 | 3.81 | nan (n=42) | 96.19 | 82.29 | 2.02/3.06 | 10896 / 261 / 42 | 218/0 | 0 | 60/13500 |
| E2rel | fastrtps | zstd3(60) | Reliable | loss2 | 85.24 | nan (n=42) | 14.76 | 337.77 | 361.63/412.05 | 10497 / 273 / 42 | 42/6922 | 0 | 268/13093 |
| E2rel | fastrtps | raw(500) | Reliable | loss0.5 | 97.14 | nan (n=346) | 2.86 | 14.04 | 312.76/461.93 | 52507 / 1940 / 22 | 173/75441 | 0 | 444/87515 |
| E2rel | fastrtps | raw(500) | Reliable | loss2 | 100.0 | nan (n=346) | 0.0 | None | 312.23/461.39 | 50288 / 1931 / 21 | 38/79302 | 0 | 1820/85385 |
| E2rel | fastrtps_tuned | zstd3(60) | Reliable | loss0.5 | 0.0 | nan (n=42) | 100.0 | 82.74 | 2.66/77.47 | 11098 / 265 / 42 | 225/0 | 0 | 54/14225 |
| E2rel | fastrtps_tuned | zstd3(60) | Reliable | loss2 | 84.29 | nan (n=42) | 15.71 | 115.79 | 28.22/73.59 | 23401 / 567 / 42 | 45/19709 | 0 | 533/26592 |
| E2rel | fastrtps_tuned | raw(500) | Reliable | loss0.5 | 99.05 | nan (n=346) | 0.95 | 13.27 | 27.92/78.4 | 114615 / 4666 / 21 | 138/196516 | 0 | 1025/207630 |
| E2rel | fastrtps_tuned | raw(500) | Reliable | loss2 | 100.0 | nan (n=346) | 0.0 | None | 74.08/173.57 | 117903 / 4745 / 21 | 20/202637 | 0 | 4319/208537 |
| E3mtu1400 | fastrtps | zstd3(60) | BestEffort | none | 0.0 | 0 (n=44) | 100.0 | 5.4 | 1.74/2.24 | 0 / 0 / None | 0/0 | 0 | 0/0 |
| E3mtu1400 | fastrtps | zstd3(60) | BestEffort | loss0.5 | 21.9 | 20 (n=44) | 78.1 | 5.89 | 311.79/412.02 | 0 / 0 / None | 0/0 | 0 | 66/13511 |
| E3mtu1400 | fastrtps | zstd3(60) | BestEffort | loss2 | 58.1 | 59 (n=44) | 41.9 | 5.52 | 210.84/261.9 | 0 / 0 / None | 0/0 | 0 | 256/13340 |
| E3mtu1400rel | fastrtps | zstd3(60) | Reliable | loss2 | 0.0 | nan (n=44) | 100.0 | 81.52 | 362.63/1013.08 | 0 / 0 / None | 0/0 | 0 | 248/13575 |
| E1 | cyclonedds | zstd3(60) | BestEffort | none | 0.0 | 0 (n=46) | 100.0 | 4.79 | 1.55/2.87 | 10366 / 1125 / 10 | 1125/0 | 0 | 0/0 |
| E1 | cyclonedds | zstd3(60) | BestEffort | loss0.5 | 20.48 | 21 (n=46) | 79.52 | 3.79 | 1.46/50.95 | 10317 / 1125 / 10 | 1073/0 | 0 | 71/12808 |
| E1 | cyclonedds | zstd3(60) | BestEffort | loss2 | 64.76 | 61 (n=46) | 35.24 | 5.56 | 2.75/51.3 | 10148 / 1125 / 10 | 923/0 | 0 | 273/12653 |
| E1 | cyclonedds | rvl(89) | BestEffort | none | 0.0 | 0 (n=68) | 100.0 | 5.48 | 1.56/2.27 | 15194 / 1575 / 10 | 1575/0 | 0 | 0/0 |
| E1 | cyclonedds | rvl(89) | BestEffort | loss0.5 | 24.76 | 29 (n=68) | 75.24 | 4.95 | 2.04/51.05 | 15121 / 1575 / 10 | 1513/0 | 0 | 74/17632 |
| E1 | cyclonedds | rvl(89) | BestEffort | loss2 | 85.24 | 75 (n=68) | 14.76 | 4.52 | 51.22/51.38 | 14850 / 1575 / 10 | 914/4161 | 0 | 371/17371 |
| E1 | cyclonedds | lz4(106) | BestEffort | none | 0.0 | 0 (n=81) | 100.0 | 4.47 | 1.69/2.16 | 18115 / 1884 / 10 | 1884/0 | 0 | 0/0 |
| E1 | cyclonedds | lz4(106) | BestEffort | loss0.5 | 32.38 | 33 (n=81) | 67.62 | 4.27 | 2.11/51.4 | 18023 / 1883 / 10 | 1799/0 | 0 | 97/20545 |
| E1 | cyclonedds | lz4(106) | BestEffort | loss2 | 86.19 | 81 (n=81) | 13.81 | 4.8 | 51.53/101.51 | 17779 / 1886 / 10 | 1096/5397 | 0 | 399/20326 |
| E1 | cyclonedds | raw(500) | BestEffort | none | 0.0 | 0 (n=381) | 100.0 | 4.78 | 3.72/4.39 | 54307 / 8388 / 5 | 8550/0 | 0 | 0/0 |
| E1 | cyclonedds | raw(500) | BestEffort | loss0.5 | 95.24 | 85 (n=381) | 4.76 | 3.38 | 3.69/51.61 | 54316 / 8409 / 5 | 3807/45062 | 1 | 469/87782 |
| E1 | cyclonedds | raw(500) | BestEffort | loss2 | None | 100 (n=381) | None | None | 51.24/52.75 | 52198 / 8316 / 5 | 921/72603 | 0 | 1840/86471 |
| E2rel | cyclonedds | zstd3(60) | Reliable | loss0.5 | 0.48 | nan (n=46) | 99.52 | 69.91 | 1.72/51.44 | 10319 / 1125 / 10 | 1071/0 | 0 | 68/13361 |
| E2rel | cyclonedds | zstd3(60) | Reliable | loss2 | 2.86 | nan (n=46) | 97.14 | 70.93 | 1.83/51.54 | 10159 / 1125 / 10 | 920/0 | 0 | 319/14572 |
| E2rel | cyclonedds | raw(500) | Reliable | loss0.5 | 4.29 | nan (n=381) | 95.71 | 71.89 | 2.89/3.44 | 56554 / 8907 / 6 | 3486/48269 | 0 | 714/136942 |
| E2rel | cyclonedds | raw(500) | Reliable | loss2 | 13.81 | nan (n=381) | 86.19 | 74.67 | 51.25/53.27 | 52317 / 24315 / 2 | 1007/71788 | 0 | 3279/159190 |
| E3large | cyclonedds | zstd3(60) | BestEffort | none | 0.0 | 0 (n=42) | 100.0 | 4.63 | 1.66/1.97 | 9526 / 225 / 42 | 225/0 | 0 | 0/0 |
| E3large | cyclonedds | zstd3(60) | BestEffort | loss2 | 91.43 | 57 (n=42) | 8.57 | 5.2 | 51.27/51.37 | 9331 / 225 / 42 | 25/6451 | 0 | 252/11856 |
| E4ipfrag_hi256M_t3 | fastrtps | zstd3(60) | BestEffort | loss0.5 | 20.95 | 19 (n=42) | 79.05 | 4.9 | 1.53/1.67 | 9482 / 227 / 42 | 179/46 | 0 | 67/12082 |
| E4ipfrag_hi256M_t3 | fastrtps | zstd3(60) | BestEffort | loss2 | 56.19 | 57 (n=42) | 43.81 | 5.05 | 361.87/461.88 | 9374 / 232 / 42 | 103/127 | 0 | 241/11961 |
| E4ipfrag_hi256M_t3 | fastrtps | rvl(89) | BestEffort | loss0.5 | 21.9 | 27 (n=62) | 78.1 | 5.11 | 1.79/61.46 | 14085 / 452 / 19 | 399/51 | 0 | 71/16686 |
| E4ipfrag_hi256M_t3 | fastrtps | rvl(89) | BestEffort | loss2 | 69.52 | 71 (n=62) | 30.48 | 5.4 | 411.34/461.98 | 13873 / 453 / 19 | 250/201 | 0 | 303/16450 |
| E4ipfrag_hi256M_t3 | fastrtps | raw(500) | BestEffort | loss0.5 | 81.9 | 82 (n=346) | 18.1 | 3.54 | 3.02/111.25 | 50302 / 1794 / 22 | 1452/349 | 0 | 401/81426 |
| E4ipfrag_hi256M_t3 | fastrtps | raw(500) | BestEffort | loss2 | None | 100 (n=346) | None | None | 362.13/461.63 | 50019 / 1803 / 23 | 724/1077 | 0 | 1616/80221 |
| E4ipfrag_hi256M | fastrtps | raw(500) | BestEffort | loss0.5 | 81.43 | 82 (n=346) | 18.57 | 3.82 | 112.63/212.11 | 52301 / 1796 / 23 | 1448/0 | 3 | 420/81394 |
| E4ipfrag_t3 | fastrtps | raw(500) | BestEffort | loss0.5 | 93.81 | 82 (n=346) | 6.19 | 4.43 | 2.43/2.97 | 49040 / 1800 / 21 | 592/43775 | 1 | 407/81410 |
| E5mtu1280 | fastrtps | zstd3(60) | BestEffort | none | 0.0 | 0 (n=42) | 100.0 | 4.55 | 1.52/1.89 | 11230 / 227 / 50 | 225/0 | 0 | 0/0 |
| E5mtu1280 | fastrtps | zstd3(60) | BestEffort | none | 0.0 | 0 (n=42) | 100.0 | 5.32 | 1.55/1.96 | 0 / 0 / None | 0/0 | 0 | 0/0 |
| E5mtu1280 | cyclonedds | zstd3(60) | BestEffort | none | 0.0 | 0 (n=46) | 100.0 | 3.66 | 1.43/1.65 | 11496 / 1129 / 11 | 1125/0 | 0 | 0/0 |
| E5mtu1280 | cyclonedds | zstd3(60) | BestEffort | none | 0.0 | 0 (n=46) | 100.0 | 3.68 | 1.42/1.55 | 11717 / 1129 / 12 | 1125/0 | 0 | 0/0 |
| E5mtu1280 | zenoh | zstd3(60) | BestEffort | none | 0.0 | 0 (n=42) | 100.0 | 6.02 | 1.97/2.02 | 0 / 0 / None | 0/0 | 0 | 0/0 |
| E5mtu1280 | fastrtps | zstd3(60) | BestEffort | loss2 | 94.29 | 57 (n=42) | 5.71 | 4.67 | 361.44/461.64 | 11058 / 239 / 49 | 21/8169 | 0 | 251/13645 |
| E5mtu1280 | fastrtps | zstd3(60) | BestEffort | loss2 | 66.67 | 57 (n=42) | 33.33 | 4.88 | 111.28/212.15 | 0 / 0 / None | 0/0 | 0 | 291/15330 |
| E5mtu1280 | cyclonedds | zstd3(60) | BestEffort | loss2 | 63.33 | 61 (n=46) | 36.67 | 4.02 | 51.11/51.27 | 11274 / 1131 / 11 | 878/571 | 0 | 257/13764 |
| E5mtu1280 | cyclonedds | zstd3(60) | BestEffort | loss2 | 72.38 | 61 (n=46) | 27.62 | 3.84 | 51.07/51.27 | 11479 / 1129 / 12 | 812/1325 | 0 | 288/13981 |
| E5mtu1280 | zenoh | zstd3(60) | BestEffort | loss2 | 0.0 | 57 (n=42) | 100.0 | 54.55 | 111.37/260.17 | 0 / 0 / None | 0/0 | 0 | 64/13253 |
| E6rel | cyclonedds | zstd3(60) | Reliable | delay20_loss5 | 62.86 | nan (n=46) | 36.19 | 428.8 | 165.76/252.9 | 9890 / 1125 / 9 | 393/4394 | 0 | 850/16160 |
| E6rel | fastrtps | zstd3(60) | Reliable | delay20_loss5 | 0.48 | nan (n=44) | 99.52 | 138.67 | 1368.68/1517.75 | 0 / 0 / None | 0/0 | 0 | 995/19136 |
| E6rel | cyclonedds | zstd3(60) | Reliable | outage2s | 0.0 | nan (n=46) | 100.0 | 4.25 | 1.64/2.19 | 19373 / 2100 / 10 | 2100/0 | 0 | 0/0 |
| E6rel | fastrtps | zstd3(60) | Reliable | outage2s | 0.0 | nan (n=44) | 100.0 | 5.61 | 1.88/2.26 | 0 / 0 / None | 0/0 | 0 | 0/0 |
| E6rel | cyclonedds | zstd3(60) | Reliable | outage8s | 0.0 | nan (n=46) | 100.0 | 4.15 | 1.52/1.93 | 15236 / 1650 / 10 | 1650/0 | 0 | 0/0 |
| E6rel | fastrtps | zstd3(60) | Reliable | outage8s | 0.0 | nan (n=44) | 100.0 | 5.12 | 1.66/2.27 | 0 / 0 / None | 0/0 | 0 | 0/0 |
| E6rel | cyclonedds | zstd3(60) | Reliable | rate10m | 0.0 | nan (n=46) | 100.0 | 57.01 | 1.36/1.88 | 10381 / 1125 / 10 | 1125/0 | 0 | 0/12894 |
| E6rel | fastrtps | zstd3(60) | Reliable | rate10m | 0.0 | nan (n=44) | 99.52 | 373.41 | 3.19/4.62 | 0 / 0 / None | 0/0 | 0 | 0/15330 |
| E5mtu1280 | cyclonedds | zstd3(60) | BestEffort | none | 0.0 | 0 (n=46) | 100.0 | 4.12 | 1.58/1.79 | 8 / 4 / 2 | 0/0 | 0 | 0/0 |
| E5mtu1280 | cyclonedds | zstd3(60) | BestEffort | loss2 | 70.48 | 61 (n=46) | 29.52 | 3.6 | 1.87/51.08 | 8 / 4 / 2 | 0/0 | 0 | 307/14995 |

## 표 2 — 혼합 구성 vs 단일 구성 (Depth = Zstd3, 반복 평균; 단일 구성은 run02 세트 A)

| 조건 | 구성 | n | 구간 | Depth 손실 % | Depth 사용가능 % | Depth Age p99 | 제어 Age p99 | 제어 Age max | CPU edge/central/라우터 % | 제어 손실 % |
|---|---|---|---|---|---|---|---|---|---|---|
| normal | 단일 cyclonedds | 3 | STEADY | 0.0 | 100.0 | 3.6 | 1.4 | 1.6 | — | 0.0 |
| normal | 단일 zenoh | 3 | STEADY | 0.0 | 100.0 | 6.4 | 2.1 | 2.2 | — | 0.0 |
| normal | 혼합 ctl=cyclone/depth=zenoh | 2 | STEADY | 0.0 | 100.0 | 5.5 | 1.6 | 1.8 | — | 0.0 |
| normal | 혼합 ctl=zenoh/depth=cyclone | 2 | STEADY | 0.0 | 100.0 | 4.2 | 2.1 | 2.5 | — | 0.0 |
| loss2 | 단일 cyclonedds | 3 | STEADY | 61.9 | 38.1 | 4.0 | 68.1 | 101.4 | — | 0.0 |
| loss2 | 단일 zenoh | 3 | STEADY | 1.4 | 98.4 | 191.5 | 72.8 | 174.8 | — | 0.0 |
| loss2 | 혼합 ctl=cyclone/depth=zenoh | 2 | STEADY | 0.7 | 99.3 | 115.7 | 51.2 | 100.9 | — | 0.0 |
| loss2 | 혼합 ctl=zenoh/depth=cyclone | 2 | STEADY | 63.3 | 36.7 | 4.4 | 51.4 | 52.0 | — | 0.0 |
| delay20_loss5 | 단일 cyclonedds | 3 | STEADY | 95.9 | 4.1 | 28.0 | 180.3 | 258.4 | — | 0.0 |
| delay20_loss5 | 단일 zenoh | 3 | STEADY | 82.2 | 0.5 | 2458.6 | 291.9 | 367.7 | — | 0.0 |
| delay20_loss5 | 혼합 ctl=cyclone/depth=zenoh | 2 | STEADY | 81.9 | 0.0 | 3806.3 | 188.5 | 240.7 | — | 0.0 |
| delay20_loss5 | 혼합 ctl=zenoh/depth=cyclone | 2 | STEADY | 96.2 | 3.8 | 28.8 | 185.0 | 260.7 | — | 0.0 |
| rate10m | 단일 cyclonedds | 3 | STEADY | 0.0 | 100.0 | 57.1 | 1.6 | 1.8 | — | 0.0 |
| rate10m | 단일 zenoh | 3 | STEADY | 0.0 | 100.0 | 60.5 | 2.4 | 2.5 | — | 0.0 |
| rate10m | 혼합 ctl=cyclone/depth=zenoh | 2 | STEADY | 0.0 | 100.0 | 59.4 | 1.6 | 2.2 | — | 0.0 |
| rate10m | 혼합 ctl=zenoh/depth=cyclone | 2 | STEADY | 0.0 | 100.0 | 56.2 | 2.2 | 2.4 | — | 0.0 |
| outage2s | 단일 cyclonedds | 3 | PRE | 0.0 | 100.0 | 4.8 | 1.6 | 1.8 | — | 0.0 |
| outage2s | 단일 cyclonedds | 3 | OUTAGE | 100.0 | 0.0 | — | 464.4 | 464.4 | — | 75.2 |
| outage2s | 단일 cyclonedds | 3 | RECOVERY | 0.0 | 100.0 | 3.7 | 1.3 | 1.3 | — | 0.0 |
| outage2s | 단일 cyclonedds | 3 | POST | 0.0 | 100.0 | 4.5 | 1.6 | 2.2 | — | 0.0 |
| outage2s | 단일 zenoh | 3 | PRE | 0.0 | 100.0 | 6.9 | 2.1 | 2.3 | — | 0.0 |
| outage2s | 단일 zenoh | 3 | OUTAGE | 90.0 | 0.0 | 1786.0 | 2060.2 | 2060.2 | — | 57.4 |
| outage2s | 단일 zenoh | 3 | RECOVERY | 5.6 | 94.4 | 6.2 | 30.9 | 30.9 | — | 0.0 |
| outage2s | 단일 zenoh | 3 | POST | 0.0 | 100.0 | 6.6 | 2.1 | 2.6 | — | 0.0 |
| outage2s | 혼합 ctl=cyclone/depth=zenoh | 2 | PRE | 0.0 | 100.0 | 5.2 | 1.4 | 1.6 | — | 0.0 |
| outage2s | 혼합 ctl=cyclone/depth=zenoh | 2 | OUTAGE | 90.0 | 0.0 | 3135.0 | 480.7 | 480.7 | — | 74.1 |
| outage2s | 혼합 ctl=cyclone/depth=zenoh | 2 | RECOVERY | 50.7 | 49.3 | 4.4 | 1.8 | 1.8 | — | 0.0 |
| outage2s | 혼합 ctl=cyclone/depth=zenoh | 2 | POST | 0.0 | 100.0 | 5.4 | 1.5 | 1.9 | — | 0.0 |
| outage2s | 혼합 ctl=zenoh/depth=cyclone | 2 | PRE | 0.0 | 100.0 | 5.0 | 2.3 | 2.5 | — | 0.0 |
| outage2s | 혼합 ctl=zenoh/depth=cyclone | 2 | OUTAGE | 100.0 | 0.0 | — | 1509.8 | 1509.8 | — | 61.2 |
| outage2s | 혼합 ctl=zenoh/depth=cyclone | 2 | RECOVERY | 0.0 | 100.0 | 4.1 | 1.8 | 1.8 | — | 0.0 |
| outage2s | 혼합 ctl=zenoh/depth=cyclone | 2 | POST | 0.0 | 100.0 | 4.0 | 2.0 | 2.3 | — | 0.0 |
| outage8s | 단일 cyclonedds | 3 | PRE | 0.0 | 100.0 | 4.5 | 1.5 | 1.6 | — | 0.0 |
| outage8s | 단일 cyclonedds | 3 | OUTAGE | 100.0 | 0.0 | — | 470.9 | 470.9 | — | 93.8 |
| outage8s | 단일 cyclonedds | 3 | RECOVERY | 0.0 | 100.0 | 4.1 | 1.3 | 1.3 | — | 0.0 |
| outage8s | 단일 cyclonedds | 3 | POST | 0.0 | 100.0 | 3.8 | 1.4 | 1.5 | — | 0.0 |
| outage8s | 단일 zenoh | 3 | PRE | 0.0 | 100.0 | 6.7 | 2.2 | 2.3 | — | 0.0 |
| outage8s | 단일 zenoh | 3 | OUTAGE | 97.5 | 0.0 | 8070.2 | 7671.9 | 7671.9 | — | 91.3 |
| outage8s | 단일 zenoh | 3 | RECOVERY | 15.0 | 85.0 | 5.9 | 175.5 | 175.5 | — | 0.0 |
| outage8s | 단일 zenoh | 3 | POST | 0.0 | 100.0 | 6.6 | 2.0 | 2.4 | — | 0.0 |
| outage8s | 혼합 ctl=cyclone/depth=zenoh | 2 | PRE | 0.0 | 100.0 | 5.6 | 1.5 | 1.6 | — | 0.0 |
| outage8s | 혼합 ctl=cyclone/depth=zenoh | 2 | OUTAGE | 97.5 | 0.0 | 13025.6 | 495.8 | 495.8 | — | 93.5 |
| outage8s | 혼합 ctl=cyclone/depth=zenoh | 2 | RECOVERY | 81.6 | 18.4 | 5.2 | 1.3 | 1.3 | — | 0.0 |
| outage8s | 혼합 ctl=cyclone/depth=zenoh | 2 | POST | 0.0 | 100.0 | 5.5 | 1.4 | 1.5 | — | 0.0 |
| outage8s | 혼합 ctl=zenoh/depth=cyclone | 2 | PRE | 0.0 | 100.0 | 4.5 | 2.2 | 2.4 | — | 0.0 |
| outage8s | 혼합 ctl=zenoh/depth=cyclone | 2 | OUTAGE | 100.0 | 0.0 | — | 6985.3 | 6985.3 | — | 91.2 |
| outage8s | 혼합 ctl=zenoh/depth=cyclone | 2 | RECOVERY | 0.0 | 100.0 | 3.8 | 21.3 | 21.3 | — | 0.0 |
| outage8s | 혼합 ctl=zenoh/depth=cyclone | 2 | POST | 0.0 | 100.0 | 4.2 | 2.0 | 2.4 | — | 0.0 |

## 표 3 — 디코더 오류 내성 (손상 10 % 주입, Cyclone, 정상 링크)

| 코덱 | 정책 | Central 비정상 종료 | 손상 주입 프레임 | 주입 프레임 처리(모드/결과) | 잘못된 픽셀 수용 | 정상 프레임 오폐기 | 전체 status | Central 마지막 로그 |
|---|---|---|---|---|---|---|---|---|
| zstd3 | safe | False | 19 | {'bitflip/REJECT_CODEC': 4, 'byteset/REJECT_CODEC': 3, 'garbage_tail/REJECT_CODEC': 4, 'truncate/REJECT_CODEC': 4, 'zero_head/REJECT_CODEC': 4} | 0 | 0 | {'OK': 206, 'REJECT_CODEC': 19} | ["CENTRAL_DONE rows=2626 ctrl_sent=341 depth_decode_ms_p50=1.81 p99=2.38 status={'OK': 206, 'REJECT_CODEC': 19} died=None"] |
| zstd3 | strict | False | 19 | {'bitflip/REJECT_CODEC': 4, 'byteset/REJECT_CODEC': 3, 'garbage_tail/REJECT_CODEC': 4, 'truncate/REJECT_CODEC': 4, 'zero_head/REJECT_CODEC': 4} | 0 | 0 | {'OK': 206, 'REJECT_CODEC': 19} | ["CENTRAL_DONE rows=2626 ctrl_sent=341 depth_decode_ms_p50=1.84 p99=2.39 status={'OK': 206, 'REJECT_CODEC': 19} died=None"] |
| lz4 | safe | False | 19 | {'bitflip/REJECT_CODEC': 3, 'bitflip/REJECT_OTHER': 1, 'byteset/REJECT_CODEC': 2, 'byteset/REJECT_OTHER': 1, 'garbage_tail/REJECT_CODEC': 4, 'truncate/REJECT_CODEC': 4, 'zero_head/REJECT_OTHER': 4} | 0 | 0 | {'OK': 206, 'REJECT_CODEC': 13, 'REJECT_OTHER': 6} | ["CENTRAL_DONE rows=2626 ctrl_sent=341 depth_decode_ms_p50=1.53 p99=2.06 status={'OK': 206, 'REJECT_CODEC': 13, 'REJECT_OTHER': 6} died=None"] |
| lz4 | strict | True | 19 | {'bitflip/NOT_RECEIVED': 4, 'byteset/NOT_RECEIVED': 3, 'garbage_tail/NOT_RECEIVED': 4, 'truncate/NOT_RECEIVED': 4, 'zero_head/NOT_RECEIVED': 4} | 0 | 0 | {'OK': 3} | ["CENTRAL_DONE rows=39 ctrl_sent=25 depth_decode_ms_p50=2.08 p99=2.35 status={'OK': 3} died=LZ4BlockError: Decompression failed: corrupt input or insufficient space in destination buffer."] |
| rvl | safe | False | 19 | {'bitflip/REJECT_CODEC': 4, 'byteset/REJECT_CODEC': 3, 'garbage_tail/REJECT_CODEC': 4, 'truncate/REJECT_CODEC': 4, 'zero_head/REJECT_CODEC': 4} | 0 | 0 | {'OK': 206, 'REJECT_CODEC': 19} | ["CENTRAL_DONE rows=2626 ctrl_sent=341 depth_decode_ms_p50=2.26 p99=2.83 status={'OK': 206, 'REJECT_CODEC': 19} died=None"] |
| rvl | strict | False | 19 | {'bitflip/REJECT_CODEC': 4, 'byteset/REJECT_CODEC': 3, 'garbage_tail/REJECT_CODEC': 4, 'truncate/REJECT_CODEC': 4, 'zero_head/REJECT_CODEC': 4} | 0 | 0 | {'OK': 206, 'REJECT_CODEC': 19} | ["CENTRAL_DONE rows=2626 ctrl_sent=341 depth_decode_ms_p50=2.27 p99=2.87 status={'OK': 206, 'REJECT_CODEC': 19} died=None"] |
