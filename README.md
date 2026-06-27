# 🚁🔥 Firefighting Drone Simulator

ROS 2 **Jazzy** + Gazebo **Harmonic** 기반 소방 드론 시뮬레이터.
드론 카메라가 불을 찾아 접근하고, 물탱크 차에서 이어진 호스로 물을 뿌려 화재를 진압하는 전체 파이프라인을
**키네마틱 → 동역학** 2단계로 구현했습니다.

> A firefighting drone simulator on ROS 2 Jazzy + Gazebo Harmonic. The drone detects fire with
> its camera, approaches, and extinguishes it with water sprayed through a hose connected to a
> ground water-tank truck. Built in two stages: kinematic first, then dynamics.

---

## 핵심 흐름

```
카메라 영상 → 화재 감지(색상→YOLO) → 불 위치 추정 → 드론 접근/조준 → 물 분사 → 명중 판정 → 소화 완료
```

`fire_detector` → `/fire_target` → `drone_controller` → `/cmd_vel` → `spray_controller` → `/fire_state`,
전체를 `mission_manager` 상태기계(탐색 → 접근 → 조준 → 분사 → 소화확인 → 완료)가 지휘합니다.

## 패키지

| 패키지 | 역할 |
|--------|------|
| `firedrone_msgs` | 커스텀 메시지 (`FireDetection`, `FireState`) |
| `firedrone_description` | 드론·불난 건물·물탱크 차·호스·월드 SDF 모델 |
| `firedrone_perception` | 불 탐지 (`fire_detector.py`, OpenCV HSV → YOLOv5 교체형) |
| `firedrone_control` | `drone_controller` / `spray_controller` / `mission_manager` |
| `firedrone_bringup` | launch 파일 + ros_gz 브리지 설정 |
| `py_pubsub` | ROS 2 학습용 talker/listener 예제 |

## 빠른 시작

```bash
# 1) ROS 2 Jazzy + Gazebo Harmonic 설치 (Ubuntu 24.04)
sudo apt install ros-jazzy-desktop ros-jazzy-ros-gz \
                 python3-colcon-common-extensions python3-rosdep

# 2) 빌드
cd ~/ros2_ws
rosdep install -i --from-path src --rosdistro jazzy -y
colcon build
source install/setup.bash

# 3) 실행
ros2 launch firedrone_bringup drone_world.launch.py            # 키네마틱 비행
ros2 launch firedrone_bringup full_mission.launch.py rqt:=true # 전체 자동 미션 (GUI 권장)
```

> ⚠️ 헤드리스(GUI 없는) 환경에선 카메라가 과노출될 수 있습니다. 실제 PC의 WSLg + GPU에서
> Gazebo **창**이 뜨도록 GUI로 실행하세요.

## 문서

브라우저로 `docs/site/index.html`을 열면 전체 문서를 볼 수 있습니다.

- **보고서** (`docs/site/report.html`) — 무엇을·왜·어떻게, 단계별 구현, 검증 결과
- **기초 공부** (`docs/site/study.html`) — ROS 2 / Jazzy / Gazebo 개념 설명
- **직접 만들기** (`docs/site/guide.html`) — 처음부터 따라하는 빌드 가이드
- 단계별 학습 노트: `docs/learn/`

## 상태

- ✅ 키네마틱 단계: 비행·화재 탐지·분사·소화 동작 검증 완료
- 🚧 동역학 단계: 로터/반동/호스 구현, 호버링 안정화 튜닝 진행 중

## 라이선스

별도 명시 전까지 학습·연구용 참고 코드로 공개합니다.
