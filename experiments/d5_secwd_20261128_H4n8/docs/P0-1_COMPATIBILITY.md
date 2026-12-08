# P0-1 설치본의 DDS 보안 지원과 기존 전송 구성 호환 (2026-11-28, 노트북 격리 netns)

## 설치 버전 (이 노트북. LIMO 설치본은 확인하지 않았다)
| 패키지 | 버전 |
|---|---|
| ros-humble-fastrtps | 2.6.12 (`HAVE_SECURITY=1`, libssl 3.0.2 링크) |
| rmw-fastrtps-cpp | 6.2.11 |
| sros2 | 0.10.9 |
| fastcdr / rclcpp / rclpy | 1.0.29 / 16.0.23 / 3.3.22 |
| Discovery Server | `fast-discovery-server`(Fast DDS 2.6.12 동봉, 도구 표시 1.0.0) |

## 공식 문서 (서로 어긋남 — 실험으로 판정)
- [v2.6.12 Discovery Server 문서](https://fast-dds.docs.eprosima.com/en/v2.6.12/fastdds/discovery/discovery_server.html) 보안 절:
  Discovery Server 보안 지원은 **v2.10.0부터**라고 적혀 있다.
- [2.6.x 릴리스 노트](https://raw.githubusercontent.com/eProsima/Fast-DDS/2.6.x/versions.md): 2.6.7에 "Discovery Server 보안 통신 활성화" 항목이 있다.
- 두 내용은 읽기 대행 도구의 보고를 옮긴 것이며 원문 재확인은 하지 않았다.

## 실험 결과 (`security/run_probe*.sh`, 원본 `runs/p01`~`p07`)
| 구성 | 크기 100 B / 50 KB 수신 | run |
|---|---|---|
| 보안 없음 + Discovery Server + UDP 1200 B (기존 D2) | 정상 | p01 A, p02 |
| 보안 + Discovery Server (서버에도 같은 CA 인증서, 도메인 0·220, 기본/1200 B 전송) | **0 / 0** | p01 B, p02, p03 |
| 보안 + Discovery Server 없음 + 기본 전송 | 79/80, 79/80 | p02 |
| 보안 + 전송 `maxMessageSize` 1200·1400·2000·4000 | **0** (인증 핸드셰이크 불성립으로 추정) | p02, p03 |
| 보안 + 전송 `maxMessageSize` 8000 이상 | 정상 | p03 |
| 보안 + 정적 피어 + writer 속성 `fastdds.max_message_size=1200` | 정상 | p04 |

즉 **기존 조합(Discovery Server + 전송 1200 B)에 SROS2를 그대로 얹을 수 없다.** 미들웨어는 올리지 않았다.

## 두 호스트 가상 링크(MTU 1280, 멀티캐스트 끔)에서의 대역 (50 KB × 10 Hz, p04~p07)
| 구성 | Edge→Central Mbit/s | IP 조각 |
|---|---|---|
| 보안 없음, writer 1200 | 3.67~3.73 | 0 |
| 보안(기본 거버넌스: RTPS 서명+토픽 암호화), writer 1200 | **11.2~11.8** | 28~33 (핸드셰이크) |
| 같음, writer 제한 없음 | 3.47 | **4,092** (데이터 조각화) |
| 같음, writer 4000 | 3.86 | 4,785 |
| 보안, RTPS 서명, **토픽 개별 보호 없음**, writer 1200 | **4.18** | 33 (핸드셰이크) |
| 보안, RTPS 보호 없음, 토픽 서명, writer 1200 | 4.17 | 33 |

- 기본 보호에서는 1200 B 패킷의 대부분이 보안 오버헤드가 되어 패킷 수가 약 5배였다(p06 크기 분포). 짧은 heartbeat 설정과는 무관(p05).
- 핸드셰이크 데이터그램(최대 약 5.8 KB)은 MTU 1280에서 **IP 조각**이 된다. 연결할 때만 발생한다. 실제 Tailscale에서 통과하는지는 확인하지 않았다.

## 시험한 후보 구성 (기본값 아님 — 변경 제안)
1. Discovery Server를 없애고 **정적 피어**(`initialPeersList`, 참가자 범위 20) — `security/static_peer_xml.py`.
2. 전송 상한은 기본(핸드셰이크용), 데이터 writer에 `fastdds.max_message_size=1200`.
3. 거버넌스: 미인증 거부·참가 제어·토픽 읽기/쓰기 접근 제어, **RTPS 서명**, 일반 토픽은 암호화, `rt/camera/depth/*`만 개별 보호 끔
   (`security/sign_governance.py`).
4. 역할별 최소 권한(`security/link_roles.py`). 개인 키는 실행마다 `/tmp`의 0700 임시 저장소에 만들고 지운다(증거 폴더에는 정책·거버넌스만).

## 전체 체인에서 추가로 확인한 것
- 데이터 writer의 1200 B 제한이 LIMO 내부 원본 Depth(512 KB)에도 걸리면 Depth가 도착하지 않았다(a04). 대용량 로컬 토픽은 이름별
  프로파일로 제외해야 한다(`LINK_UNLIMITED`).
- 지연·대역·IP 조각·Depth 빈도 비교는 보고서 4절 (공개본 미포함).
- 권한 없는 구독 생성이 거부된 직후 시험 프로세스가 core dump로 종료한 사례 1회(a07), 보안 구성 기동 멈춤 1회(a08).

## 대안 비교 (채택 결정 필요)
| 대안 | 송신자 인증 | 기존 D2 구성 유지 | 상태 |
|---|---|---|---|
| A. 위 후보(정적 피어 + SROS2) | 인증서 기반 | 발견 방식 변경, 1200 B는 writer 속성으로 유지 | 가상망 시험(아래 문서) |
| B. Fast DDS 2.10+ 로 올려 Discovery Server 유지 | 인증서 기반 | 미들웨어 업그레이드 | **하지 않음**(요청 범위 밖, 미시험) |
| C. 기존 구성 유지 + 메시지 인증(표준 HMAC, 검증된 라이브러리) | 명령·서비스에 한함. 발견·센서 보호 없음, 키 배포 설계 필요 | 유지 | 설계·구현 안 함. 독자 암호는 만들지 않는다 |
| D. 기존 구성 + 네트워크 격리만(전용 AP, Tailscale ACL) | **참가자 인증이 아님**(ACL은 호스트 단위) | 유지 | 보완책일 뿐 |

Tailscale ACL은 "어느 **호스트**가 연결할 수 있는가"를 정한다. DDS 보안은 "어느 **참가자(프로세스 신원)**가 어떤 토픽·서비스를 쓸 수
있는가"를 정한다. 같은 노트북의 다른 프로세스나 침해된 호스트는 ACL로 막지 못한다.
