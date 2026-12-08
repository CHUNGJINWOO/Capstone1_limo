# [d44] Alpamayo 전용 격리 환경 변수. ROS·시스템 Python·전역 pip를 쓰지 않는다.
# 대용량(가상환경·캐시·가중치)은 git 제외 영역 local_data 에만 둔다.
export ALPA_WORK="/home/USER_NAME/school/2026-2/Capstone1_limo/local_data/d44_alpamayo_A7r1"
export ALPA_EXP="/home/USER_NAME/school/2026-2/Capstone1_limo/experiments/d44_alpamayo_20261205_A7r1"
export UV_PROJECT_ENVIRONMENT="$ALPA_WORK/venv"
export UV_CACHE_DIR="$ALPA_WORK/uv-cache"
export UV_PYTHON_INSTALL_DIR="$ALPA_WORK/managed-python"
export HF_HOME="$ALPA_WORK/hf-cache"
export HF_HUB_DISABLE_TELEMETRY=1
export EDGE_ROBOTICS_MODEL="$ALPA_WORK/checkpoint"
unset PYTHONPATH PYTHONHOME AMENT_PREFIX_PATH LD_LIBRARY_PATH ROS_DISTRO
export PYTHONNOUSERSITE=1
