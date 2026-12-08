# 보안 구성의 기동 실패와 비정상 종료 (2026-11-28)

## 정정: SECWD a08은 '무응답'이 아니라 SIGSEGV였다
SECWD 보고서는 "central_net이 로그 없이 시작 중 멈춤"이라고 적었다. 같은 실행의 콘솔 기록
(`d5_secwd_20261128_H4n8/runs/a08-secure-authz-codec.console.log`)에 `Segmentation fault (core dumped)`가 central_net PID(635826)로
남아 있다. **멈춘 것이 아니라 시작 중에 죽었다.** 코어 파일은 없다(core 크기 제한 0). 어느 DataReader였는지는 알 수 없다.

## 원인 A — 권한 거부 직후 core dump (결정적 재현, 상류 결함)
- 재현 `analysis/run_denied_crash.sh` → `runs/c01-denied-crash`: 권한 없는 **구독** 9/9 SIGSEGV(rc 139). 권한 없는 발행·서비스 client는
  예외로 처리된다(rc 0).
- gdb: `rmw_create_subscription` → `StatusCondition::set_enabled_statuses` 에서 SIGSEGV.
- 소스(설치 버전 태그, 읽기 대행 보고): `rmw_fastrtps_shared_cpp` 6.2.11 `create_datareader`는 `if (!data_reader && …)`로 **포인터의 주소**를
  검사해 생성 실패에도 `true`를 반환하고, `rmw_fastrtps_cpp/subscription.cpp`가 null `data_reader_`를 바로 사용한다.
  <https://github.com/ros2/rmw_fastrtps/blob/6.2.11/rmw_fastrtps_shared_cpp/src/utils.cpp>
- 의미: 이 설치본에서는 **DataReader 생성이 어떤 이유로든 실패하면 프로세스가 죽는다.** a08의 SIGSEGV도 이 경로일 가능성이 있으나
  (증거: 같은 신호, 구독 생성 단계) 확인하지 못했다.
- 권한 없는 **발행**: Python은 예외, C++ `depth_codec`은 처리되지 않은 `RCLError`로 abort(s03의 시험 설정 오류에서 40/40).

## 원인 B — 종료 중 힙 손상(보안 구성에서 관찰)
SIGINT로 정상 종료를 요청한 뒤의 메모리 오류만 센다(`runs/s0*/exits.csv`와 해당 로그; 각 반복에서 정지 신호 **전에** 죽은 프로세스는
유효 실행에서 0건). 반복마다 Edge Gate·중계·Watchdog·코덱·central_net을 새로 띄우고 약 1 s 뒤 종료했다.

| 실행 | 조건 | 반복 | 힙 손상(SIGABRT) | SIGSEGV | 발생 프로세스 |
|---|---|---|---|---|---|
| s03 | 보안(코덱은 설정 오류라 제외) | 40 | 10 | 0 | net 5, wd 3, gate 2 |
| s04 | 보안 | 40 | 12 | 1 | gate 6+1, net 4, codec 1, wd 1 |
| s05 | **비보안**(같은 정적 피어) | 40 | **0** | **0** | — |
| s06 | 보안 + 계산 루프 24개 | 40 | 1 | 1 | wd 1, net 1 |

- 관찰: 보안 120회 반복에서 25건, 비보안 40회에서 0건. 같은 조건 비교(s04 대 s05)는 13건 대 0건이다. 보안 기능 사용과 **상관**이 있고,
  어느 라이브러리의 결함인지는 확정하지 못했다(`tcache_thread_shutdown(): unaligned tcache chunk detected`; Python 두 건은 `destroy_node` 중,
  C++ Gate·코덱은 종료 신호 뒤). 비보안 구성으로 바꾸는 근거로 쓰지 않는다(폴백 금지).
- 메모리 오류와 별개로, 종료 경합(`context is invalid` 예외)은 보안·비보안 모두에서 났다. Safety Gate의 exit 1은 `ExternalShutdownException`이다.
- 한계: 실행 시간 약 1 s의 단명 시험이다. **장시간 운용 중** 힙 손상 여부는 이 시험으로 알 수 없다. 운용 중 한 프로세스가 죽으면
  명령 경로는 신선도 만료로 닫혀야 한다(Watchdog 장애 시험에서 확인 대상).

## 대응 (후보)
| 대응 | 내용 |
|---|---|
| 기동 감시 `startup_guard` | 단계 로그(init→rclpy→participant→subscriptions→ready), 한도 초과 시 스택 덤프 후 종료, `faulthandler`로 SIGSEGV·SIGABRT 위치 기록 |
| 정책 완전성 | 허용되지 않은 구독 = 크래시이므로, 모든 정상 프로세스의 기동을 보안 구성 시험에 포함한다. 정책 변경 후 반드시 재시험 |
| fail-closed | 죽은 프로세스는 명령 경로를 열지 않는다(보안 설정 누락 시험·Watchdog 장애 시험). 자동 재시작 감시는 만들지 않았다(D6 항목) |
| 상류 | rmw_fastrtps 수정·업그레이드는 하지 않았다(미들웨어 유지 지시). 상류 보고는 제안 |

## 기동 반복 결과
| 실행 | 조건 | 반복 | ready | ready 시간 p50 / 최대 | ready 전 사망 | 비고 |
|---|---|---|---|---|---|---|
| s01 | 보안 | — | — | — | — | **무효**: 실행기 `wait`가 netns 대기 프로세스까지 기다려 멈춤 |
| s02 | 보안 | 40 | 40 | 0.37 / 0.42 s | 0 | 종료 코드 미기록 |
| s03 | 보안 | 40 | 40 | 0.39 / 0.56 s | central_net 0 | 코덱 40/40 사망은 시험 설정 오류(`NOTE.txt`) |
| s04 | 보안 | 40 | 40 | 0.39 / 0.55 s | 0 | |
| s05 | 비보안 | 40 | 40 | 0.38 / 0.52 s | 0 | |
| s06 | 보안 + 부하 24 | 40 | 40 | 0.81 / 1.54 s | 0 | `LEAK_CHECK=1`: 부하 루프 잔류(`NOTE.txt`) |

- 보안 구성 160회 기동에서 a08의 기동 중 SIGSEGV는 **재현되지 않았다.** 원인 A의 경로(DataReader 생성 실패)는 정상 정책에서는
  밟히지 않으므로, a08이 왜 그 실행에서만 실패했는지는 **미확정**이다. `startup_guard`·`faulthandler`는 재발 시 위치를 남기기 위한 것이다.

## 기동 감시의 멈춤 주입 시험
| 실행 | 주입 | 결과 |
|---|---|---|
| s07 | central_net이 `participant` 단계 뒤 멈춤, 한도 5 s | **PASS**: 스택 덤프 후 종료 코드 1, ready 전 종료 |
| s08 | 중계 멈춤 | **무효**: 중계에 해당 단계가 없어 주입이 실행되지 않음(`INVALID.txt`) |
| s09 | 중계에 단계 추가 후 같은 주입 | **PASS**: 스택 덤프 후 종료 코드 1 |

적용 범위는 `central_net`과 중계뿐이다. Edge Gate·Watchdog·Safety Gate·코덱(기존 설치본)은 바꾸지 않았으므로 이들의 시작 중 멈춤은 감시하지 않는다.

## Gazebo 구성에서의 종료 중 충돌 (gz01~gz08)
| 구분 | 보안(gz01~gz08, 8회) | 비보안 기존(안정화 s45·s46·s48의 `edge.log`) |
|---|---|---|
| `parameter_bridge` SIGSEGV(−11) | 8회 모두 | 0 |
| `ign gazebo` SIGABRT(−6) | 3회(gz03·gz04·gz08) | 0 |
| 그 밖 −6 (`ground_truth_publisher`·`odom_tf_relay`) | gz02 1, gz07 1 | 0 |

모두 첫 중단 신호 **뒤**(종료 중)이며 `tcache_thread_shutdown(): unaligned tcache chunk detected`가 3건 남았다. 비교는 같은 날 다른 후보의
실행이므로 보안만 다른 대조 실험은 아니다. 원인 B와 같은 양상이다. 실행 중 충돌은 관찰되지 않았다.
SIGINT 종료 코드(−2, 1)는 두 구성 모두에 있다.
