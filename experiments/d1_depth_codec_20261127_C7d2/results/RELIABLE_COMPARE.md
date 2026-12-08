| 조건 | 후보 | n | 구간 | Depth 손실 % | 사용가능 % | Depth Age p99 | Depth Age max | 폐기된 오래된 프레임 | 제어 Age p99 | 제어 Age max |
|---|---|---|---|---|---|---|---|---|---|---|
| delay20_loss5 | Fast DDS 기본 BE | 3 | STEADY | 98.4 | 1.6 | 29.0 | 29.0 | 0 | 435.6 | 475.4 |
| delay20_loss5 | Cyclone BE | 3 | STEADY | 95.9 | 4.1 | 28.0 | 28.0 | 0 | 180.3 | 258.4 |
| delay20_loss5 | Zenoh(TCP) BE | 3 | STEADY | 82.2 | 0.5 | 2458.6 | 2458.6 | 36 | 291.9 | 367.7 |
| delay20_loss5 | Cyclone Reliable | 1 | STEADY | 62.9 | 36.2 | 428.8 | 428.8 | 2 | 165.8 | 252.9 |
| delay20_loss5 | Fast DDS mtu1400 Reliable | 1 | STEADY | 0.5 | 99.5 | 138.7 | 143.1 | 0 | 1368.7 | 1517.8 |
| rate10m | Fast DDS 기본 BE | 3 | STEADY | 0.0 | 100.0 | 57.8 | 58.3 | 0 | 1.6 | 1.8 |
| rate10m | Cyclone BE | 3 | STEADY | 0.0 | 100.0 | 57.1 | 57.4 | 0 | 1.6 | 1.8 |
| rate10m | Zenoh(TCP) BE | 3 | STEADY | 0.0 | 100.0 | 60.5 | 61.2 | 0 | 2.4 | 2.5 |
| rate10m | Cyclone Reliable | 1 | STEADY | 0.0 | 100.0 | 57.0 | 57.2 | 0 | 1.4 | 1.9 |
| rate10m | Fast DDS mtu1400 Reliable | 1 | STEADY | 0.0 | 99.5 | 373.4 | 383.0 | 1 | 3.2 | 4.6 |
| outage2s | Fast DDS 기본 BE | 3 | OUTAGE | 100.0 | 0.0 | — | — | 0 | 574.4 | 574.4 |
| outage2s | Fast DDS 기본 BE | 3 | RECOVERY | 0.0 | 100.0 | 5.1 | 5.1 | 0 | 2.2 | 2.2 |
| outage2s | Fast DDS 기본 BE | 3 | POST | 0.0 | 100.0 | 5.2 | 6.1 | 0 | 1.5 | 1.9 |
| outage2s | Cyclone BE | 3 | OUTAGE | 100.0 | 0.0 | — | — | 0 | 464.4 | 464.4 |
| outage2s | Cyclone BE | 3 | RECOVERY | 0.0 | 100.0 | 3.7 | 3.7 | 0 | 1.3 | 1.3 |
| outage2s | Cyclone BE | 3 | POST | 0.0 | 100.0 | 4.5 | 5.1 | 0 | 1.6 | 2.2 |
| outage2s | Zenoh(TCP) BE | 3 | OUTAGE | 90.0 | 0.0 | 1786.0 | 1786.0 | 3 | 2060.2 | 2060.2 |
| outage2s | Zenoh(TCP) BE | 3 | RECOVERY | 5.6 | 94.4 | 6.2 | 6.2 | 0 | 30.9 | 30.9 |
| outage2s | Zenoh(TCP) BE | 3 | POST | 0.0 | 100.0 | 6.6 | 7.3 | 0 | 2.1 | 2.6 |
| outage2s | Cyclone Reliable | 1 | OUTAGE | 93.5 | 6.5 | 71.5 | 71.5 | 0 | 451.1 | 451.1 |
| outage2s | Cyclone Reliable | 1 | RECOVERY | 0.0 | 100.0 | 7.5 | 7.5 | 0 | 3.4 | 3.4 |
| outage2s | Cyclone Reliable | 1 | POST | 0.0 | 100.0 | 4.2 | 4.9 | 0 | 1.6 | 2.2 |
| outage2s | Fast DDS mtu1400 Reliable | 1 | OUTAGE | 96.7 | 3.3 | 80.1 | 80.1 | 0 | 480.8 | 480.8 |
| outage2s | Fast DDS mtu1400 Reliable | 1 | RECOVERY | 0.0 | 100.0 | 15.1 | 15.1 | 0 | 2.8 | 2.8 |
| outage2s | Fast DDS mtu1400 Reliable | 1 | POST | 0.0 | 100.0 | 5.6 | 6.0 | 0 | 1.9 | 2.3 |
| outage8s | Fast DDS 기본 BE | 3 | OUTAGE | 100.0 | 0.0 | — | — | 0 | 474.5 | 474.5 |
| outage8s | Fast DDS 기본 BE | 3 | RECOVERY | 0.0 | 100.0 | 4.7 | 4.7 | 0 | 1.2 | 1.2 |
| outage8s | Fast DDS 기본 BE | 3 | POST | 0.0 | 100.0 | 5.3 | 5.5 | 0 | 1.5 | 2.0 |
| outage8s | Cyclone BE | 3 | OUTAGE | 100.0 | 0.0 | — | — | 0 | 470.9 | 470.9 |
| outage8s | Cyclone BE | 3 | RECOVERY | 0.0 | 100.0 | 4.1 | 4.1 | 0 | 1.3 | 1.3 |
| outage8s | Cyclone BE | 3 | POST | 0.0 | 100.0 | 3.8 | 4.3 | 0 | 1.4 | 1.5 |
| outage8s | Zenoh(TCP) BE | 3 | OUTAGE | 97.5 | 0.0 | 8070.2 | 8070.2 | 3 | 7671.9 | 7671.9 |
| outage8s | Zenoh(TCP) BE | 3 | RECOVERY | 15.0 | 85.0 | 5.9 | 5.9 | 0 | 175.5 | 175.5 |
| outage8s | Zenoh(TCP) BE | 3 | POST | 0.0 | 100.0 | 6.6 | 6.8 | 0 | 2.0 | 2.4 |
| outage8s | Cyclone Reliable | 1 | OUTAGE | 99.2 | 0.8 | 70.8 | 70.8 | 0 | 470.8 | 470.8 |
| outage8s | Cyclone Reliable | 1 | RECOVERY | 0.0 | 100.0 | 7.0 | 7.0 | 0 | 1.5 | 1.5 |
| outage8s | Cyclone Reliable | 1 | POST | 0.0 | 100.0 | 4.2 | 5.0 | 0 | 1.5 | 1.9 |
| outage8s | Fast DDS mtu1400 Reliable | 1 | OUTAGE | 99.2 | 0.8 | 80.9 | 80.9 | 0 | 461.2 | 461.2 |
| outage8s | Fast DDS mtu1400 Reliable | 1 | RECOVERY | 0.0 | 100.0 | 16.6 | 16.6 | 0 | 1.6 | 1.6 |
| outage8s | Fast DDS mtu1400 Reliable | 1 | POST | 0.0 | 100.0 | 5.1 | 6.9 | 0 | 1.7 | 2.3 |
