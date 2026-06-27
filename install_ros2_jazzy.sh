#!/usr/bin/env bash
# =============================================================================
# Phase 0 설치 스크립트 — ROS 2 Jazzy + Gazebo Harmonic (Ubuntu 24.04 / WSL)
# =============================================================================
# 이 스크립트는 sudo(비밀번호)가 필요합니다. 한 번 실행하면 비밀번호를 1회 물어봅니다.
#   사용법:  bash ~/ros2_ws/install_ros2_jazzy.sh
# 다운로드가 수 GB라 시간이 걸립니다(네트워크에 따라 10~30분).
# =============================================================================
set -e

echo ">>> [1/6] 로케일 설정"
sudo apt update
sudo apt install -y locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8

echo ">>> [2/6] ROS 2 apt 저장소 추가"
sudo apt install -y software-properties-common curl
sudo add-apt-repository -y universe
ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
  | grep -F "tag_name" | awk -F\" '{print $4}')
CODENAME=$(. /etc/os-release && echo "$VERSION_CODENAME")
curl -L -o /tmp/ros2-apt-source.deb \
  "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.${CODENAME}_all.deb"
sudo apt install -y /tmp/ros2-apt-source.deb

echo ">>> [3/6] 패키지 목록 갱신/업그레이드"
sudo apt update
sudo apt upgrade -y

echo ">>> [4/6] ROS 2 Jazzy 데스크톱 + 개발도구"
sudo apt install -y ros-jazzy-desktop ros-dev-tools
sudo apt install -y python3-colcon-common-extensions python3-rosdep

echo ">>> [5/6] Gazebo Harmonic 연동 + 프로젝트 의존성"
sudo apt install -y ros-jazzy-ros-gz          # gz-sim/bridge/image 메타패키지 (Harmonic)
sudo apt install -y ros-jazzy-cv-bridge ros-jazzy-rqt-image-view python3-opencv

echo ">>> [6/6] rosdep 초기화"
sudo rosdep init 2>/dev/null || true
rosdep update

echo ""
echo "============================================================"
echo " 설치 완료! 새 터미널에서 다음을 확인하세요:"
echo "   source /opt/ros/jazzy/setup.bash"
echo "   ros2 --version ;  gz sim --versions"
echo " 그 다음 빌드:"
echo "   cd ~/ros2_ws && rosdep install -i --from-path src --rosdistro jazzy -y"
echo "   colcon build && source install/setup.bash"
echo "============================================================"
