# [d45] 학습 전용 격리 환경. d44 추론 venv·ROS·시스템 Python은 변경하지 않는다.
# 가중치(체크포인트)는 d44 것을 읽기 전용으로 재사용하고, uv 캐시도 재사용한다(새 패키지만 추가).
export D45="/home/USER_NAME/school/2026-2/Capstone1_limo/local_data/d45_alpamayo_T3k1"
export D45_EXP="/home/USER_NAME/school/2026-2/Capstone1_limo/experiments/d45_alpamayo_train_20261205_T3k1"
export UV_PROJECT_ENVIRONMENT="/home/USER_NAME/school/2026-2/Capstone1_limo/local_data/d45_alpamayo_T3k1/venv"
export UV_CACHE_DIR="/home/USER_NAME/school/2026-2/Capstone1_limo/local_data/d44_alpamayo_A7r1/uv-cache"
export UV_PYTHON_INSTALL_DIR="/home/USER_NAME/school/2026-2/Capstone1_limo/local_data/d44_alpamayo_A7r1/managed-python"
export HF_HOME="/home/USER_NAME/school/2026-2/Capstone1_limo/local_data/d45_alpamayo_T3k1/hf"
export HF_HUB_DISABLE_TELEMETRY=1
export EDGE_ROBOTICS_MODEL="/home/USER_NAME/school/2026-2/Capstone1_limo/local_data/d44_alpamayo_A7r1/checkpoint"
export ALPAMAYO2_EDGE_ROBOTICS_CHECKPOINT="/home/USER_NAME/school/2026-2/Capstone1_limo/local_data/d44_alpamayo_A7r1/checkpoint"
export RECIPE="/home/USER_NAME/school/2026-2/Capstone1_limo/local_data/d45_alpamayo_T3k1/recipes/recipes/alpamayo2edge_robotics_sft"
unset PYTHONPATH PYTHONHOME AMENT_PREFIX_PATH LD_LIBRARY_PATH ROS_DISTRO
export PYTHONNOUSERSITE=1
