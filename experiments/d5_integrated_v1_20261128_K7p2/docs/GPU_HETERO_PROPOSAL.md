# Central 노트북 이기종 연산(CPU + RTX 5060 Laptop) — 읽기 전용 조사와 후속 제안 (2026-11-28~29)

**제안 문서다. 설치·CUDA 환경 변경·알고리즘 교체·GPU 가속 구현은 하지 않았다.** Safety Gate·Motion Watchdog·Edge Command Gate는
GPU에 의존하게 만들지 않는다(모두 LIMO에서 돌며 이 제안의 대상이 아니다).

## 1. 현재 하드웨어·드라이버 (조회 시점 값)
| 항목 | 값 |
|---|---|
| CPU | Intel i7-14650HX, 논리 24 |
| RAM | 23 GiB (시험 중 사용 9~11 GiB) |
| dGPU | NVIDIA RTX 5060 Laptop, 8,151 MiB, 드라이버 595.99.02(open), `nvidia-smi` 표시 CUDA 13.2, `prime-select`=on-demand |
| iGPU | Intel(PCI 00:02.0, `card1`) / NVIDIA(`card2`) |
| CUDA 개발 도구 | `nvcc` 없음, `/usr/local/cuda` 없음. `libcuda`·`libnvidia-encode`·`libnvcuvid` 있음 |
| 유휴 상태 | VRAM 13 MiB, 프로세스 `gnome-shell`만, 약 3 W / 40~43 °C |

## 2. 지금 GPU를 쓰는가
| 대상 | 관찰 | 근거 |
|---|---|---|
| Gazebo 서버 렌더링(gpu_lidar·depth_camera) | **Intel 내장 GPU**(`Mesa Intel(R) Graphics (RPL-S)`). OGRE2가 EGL 장치를 열거하며 NVIDIA 장치를 만들었다가 버리고 Intel을 선택. 시험 중 NVIDIA 사용률 0% | `~/.ignition/rendering/ogre2.log`(gz01·gz02 통합 실행), `host_summary.json` |
| 같은 로그 | `Texture memory budget exceeded. Stalling GPU.` 경고 | 〃 |
| YOLO(기존 AI 서버) | GPU용 환경이 **있다**: `~/.local/share/robot-sim-projects/yolo_gazebo_limo/venv` — torch 2.14.1+cu130, ultralytics 8.4.211, `ai_server.py` 기본 `device=cuda:0`. TensorRT 패키지·`.engine` 파일 없음. 이번에 실행하지 않아 실제 GPU 추론·지연은 **미확인** | 파일 조회 |
| 다른 YOLO 경로 | `~/.venvs/yolo-y1`은 `+cpu` torch, `dashboard_lab/infer_assets.py`는 `device='cpu'` 고정 | 파일 조회 |
| 영상 인코딩 | 온보드 기록 노드는 `ffmpeg -c:v libx264`(CPU). 이 PC에 `ffmpeg` 명령 없음. GStreamer `nvh264enc`/`nvh264dec` 플러그인 **있음**(동작 미시험) | 소스·`gst-inspect` |
| Isaac Sim | 로컬에 `isaacsim-6.2.0`(torch 포함) 설치돼 있음. 이 작업과 무관, 실행하지 않음 | 폴더 조회 |

## 3. CPU 병목 조사 (실측, 평균 사용 코어)
| 구성 | 합계 | 상위 |
|---|---|---|
| 가상망 전체 체인(`p01-cpu-func`, Mock 센서) | **1.9 코어** | mock 0.45, central_ingress 0.23(scan·TF·XYZ 중계), central_net 0.22, gate 0.16, central_local 0.16, depth_codec 2개 0.11, depth_delivery(복원 전달) 0.07, Nav2 각 0.04~0.05 |
| Gazebo + 전체 체인(`gz02-integ-cpu`) | **4.6 코어** | ign 서버 0.62, central_net 0.48, Safety Gate 0.30, sensor_normalizer 0.25, ground_truth 0.24, 게이트·중계 각 0.23 |

- 24 논리 코어에서 호스트 평균 16%, 가장 바쁜 코어 평균 28%(최대 69%). **지금 측정한 구성에서는 CPU가 병목이 아니다.**
- 높은 항목은 대부분 Python rclpy의 직렬화·콜백이다. GPU로 옮길 연산이 아니다.
- YOLO·nvblox·PointCloud 대량 변환·영상 인코딩을 **함께** 돌린 부하는 측정하지 않았다. 실제 병목 판단은 그 측정 뒤에 해야 한다.
- 한계: 표본 간격 2 s, 프로세스 수명 평균(기동 비용 포함), 스레드·코어별 분해 없음.

## 4. 재사용 후보와 호환성 (Ubuntu 22.04 · ROS 2 Humble · Blackwell)
| 기술 | 판단 |
|---|---|
| PyTorch/ultralytics CUDA | 설치된 venv가 CUDA 13.0 빌드. Blackwell(sm_120)은 CUDA 12.8 이상·PyTorch 2.7 이상 필요(커뮤니티·NVIDIA 안내) — 버전 요건 충족. **1순위: 기존 자산** |
| TensorRT | Blackwell 지원은 10.8 이상으로 안내됨. 미설치. ultralytics export 호환은 확인 못 함. 설치 승인 필요 |
| NVENC/NVDEC | 드라이버 라이브러리·GStreamer 플러그인 있음. 웹 영상·기록 인코딩에 후보. 동작·지연 미시험 |
| Isaac ROS NITROS·nvblox | **Humble/22.04에서 RTX 50 시리즈를 공식 지원하는 릴리스를 확인하지 못했다.** 3.2는 22.04·CUDA 12.6 전용이고 Blackwell을 지원하지 않는다는 포럼 답변, 4.0은 24.04 대상. → 현재 환경에서는 **보류**(OS·ROS 이전이 필요해 보임) |
| nvCOMP | Blackwell 하드웨어 해제 엔진은 Zstandard를 다루지 않는다(Snappy·Deflate·LZ4). Zstd는 GPU 연산 경로. 현재 Depth 복원 CPU는 0.1 코어 미만 수준이라 **이득이 불분명**. 라이선스 미확인 |
| Gazebo를 NVIDIA로 | 센서 렌더링 부하를 dGPU로 옮기는 후보. Fortress의 EGL 장치 자동 선택을 바꾸는 공식 방법은 확인하지 못함(`DRI_PRIME` 등은 비공식·GLX 사례). 시험용 환경 변수 검토부터 |

## 5. 권장 우선순위 (각 단계는 별도 승인·별도 작업)
1. **측정 기반 확보:** `tools/host_resources.py`(CPU·RAM·GPU·VRAM·온도·전력·GPU 프로세스)를 모든 성능 시험에 사용. 파이프라인별
   Data Age, p50/p99/최대, 프레임 손실, 안전 체인 응답 시간(감지→바퀴 0)을 함께 기록.
2. **기존 YOLO를 GPU에서 측정:** 추론·전후처리 지연, VRAM, 안전 체인과 동시 실행 시 영향. 설치 변경 없음.
3. **Gazebo 렌더링 장치 선택 시험:** NVIDIA 선택 시 센서 주기·실시간 계수 비교(시험 환경만).
4. **영상 인코딩 NVENC:** 웹 영상 경로가 확정된 뒤 `nvh264enc` 비교.
5. TensorRT(설치 승인 필요) → 필요가 측정된 경우에만. nvblox/NITROS는 Jazzy·24.04 이전을 결정하기 전에는 검토하지 않음.

## 6. 자원 충돌·잔류 관리
- 성능 시험 전 `host_summary.json`의 `gpu_processes_at_start`·`other_test_processes_at_start` 확인, 경합이면 결과에 표시.
- GPU 프로세스도 시험 PID namespace 안에서 돌려 종료를 보장(`tools/guarded.sh`). 현재 기록기는 막지 않고 **기록만** 한다.
- VRAM 8 GB: YOLO·Gazebo·Isaac Sim 동시 실행의 상한을 정해야 한다(미측정).

## 출처
- [Isaac ROS 22.04·RTX 50 지원 포럼](https://forums.developer.nvidia.com/t/does-ubuntu-22-04-rtx-5090-support-the-use-of-isaac-ros-nvblox/349384) · [Isaac ROS 3.2 릴리스 노트](https://nvidia-isaac-ros.github.io/v/release-3.2/_sources/releases/index.rst.txt)
- [Blackwell 소프트웨어 이전 안내(CUDA 12.8·TensorRT 10.8)](https://forums.developer.nvidia.com/t/software-migration-guide-for-nvidia-blackwell-rtx-gpus-a-guide-to-cuda-12-8-pytorch-tensorrt-and-llama-cpp/321330) · [PyTorch sm_120 논의](https://discuss.pytorch.org/t/rtx-5050-sm-120-support-timeline-when-in-stable-pytorch/224288)
- [nvCOMP 해제 엔진 FAQ](https://docs.nvidia.com/cuda/nvcomp/decompression_engine_faq.html) · [Gazebo headless rendering](https://gazebosim.org/api/sim/9/headless_rendering.html)
