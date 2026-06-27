# 🚁🔥 소방 드론 시뮬레이터 — 시작 가이드 & 개념 정리

이 폴더(`~/ros2_ws`)는 ROS 2 **Jazzy** + Gazebo **Harmonic** 기반 소방 드론 시뮬레이터입니다.
1단계 목표: **역학 없이** 드론을 띄워 카메라로 불을 찾아 물을 뿌려 끄기.

> 전체 설계/단계 계획은 `Desktop/ROS2/.omc/plans/firefighting-drone-sim.md` 참고.

---

## 0. 한 장 요약 — 이게 어떻게 돌아가나요?

```
[Gazebo 3D 세계]  드론(카메라+노즐) + 불난 건물
        │  카메라 영상                    ▲ 속도명령/물분사
        ▼ (ros_gz 브리지)                 │
   fire_detector  →  /fire_target  →  drone_controller  → /cmd_vel
   (불을 색으로 찾음)                  (불을 화면 중앙에 두고 접근)
                          mission_manager (상태기계: 탐색→접근→분사→완료)
                                   │ /spray
                                   ▼
                           spray_controller (명중판정 → /fire_state)
```

핵심 아이디어 3가지:
1. **노드를 잘게 나누고 토픽으로 연결** → 한 부분만 고쳐도 나머지는 그대로(예: 색검출→YOLO 교체).
2. **드론은 키네마틱**(중력 끔 + 속도명령) → 어려운 비행 역학 없이 핵심부터.
3. **물·불은 단순 모델** → 물 입자는 시각효과, "명중"은 기하/조준 판정, 불은 체력값.

---

## 1. 핵심 용어 30초 정리

| 용어 | 뜻 |
|------|----|
| **ROS 2** | 로봇 SW를 여러 노드로 쪼개 메시지로 통신시키는 틀 (단톡방 시스템) |
| **노드(Node)** | 한 가지 일을 하는 프로그램 (예: 불탐지 노드) |
| **토픽(Topic)** | 노드끼리 데이터를 흘리는 방송 채널 (예: `/camera/image`) |
| **publish/subscribe** | 토픽에 데이터 보내기 / 받기 |
| **메시지(msg)** | 토픽에 흐르는 데이터 양식 (예: `Image`, `Twist`) |
| **패키지** | 노드·설정 묶음 (우리는 `firedrone_*` 5개) |
| **워크스페이스 / colcon** | 패키지 모음 폴더(`~/ros2_ws`) / 빌드 도구 |
| **Gazebo (gz sim)** | 3D 물리 시뮬레이터 (게임 엔진 같은 무대) |
| **SDF** | Gazebo의 월드·모델을 적는 XML 양식 |
| **ros_gz 브리지** | Gazebo ↔ ROS2 데이터 통역사 |
| **Jazzy** | ROS2 버전 이름 (Ubuntu 24.04용 LTS) |
| **Harmonic** | Jazzy와 짝인 새 Gazebo 버전 |

---

## 2. 설치 (Phase 0) — ⚠️ 직접 실행 (sudo 필요)

```bash
bash ~/ros2_ws/install_ros2_jazzy.sh        # 비밀번호 1회 입력, 10~30분
```

설치 확인:
```bash
source /opt/ros/jazzy/setup.bash
ros2 --version
gz sim --versions
```

> `source ...setup.bash`는 "이 터미널에서 ROS2를 켠다"는 뜻. 새 터미널마다 필요.
> 편하게 하려면: `echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc`

---

## 3. 빌드

```bash
cd ~/ros2_ws
rosdep install -i --from-path src --rosdistro jazzy -y   # 의존성 자동 설치
colcon build                                             # 전체 빌드
source install/setup.bash                                # 빌드 결과 켜기
```

> 빌드 후 항상 `source install/setup.bash`를 해야 우리 패키지를 인식합니다.

---

## 4. 실행 — 단계별

### Phase 1: 드론 키네마틱 비행 (카메라/AI 없음)
```bash
ros2 launch firedrone_bringup drone_world.launch.py
```
- Gazebo 창이 뜨고, 드론이 5초 후 상승→전진하면 성공.
- 확인: `ros2 topic echo /model/firedrone/odometry` (위치 변화)

### Phase 2~4: 전체 자동 미션 (탐색→감지→접근→분사→소화)
```bash
ros2 launch firedrone_bringup full_mission.launch.py rqt:=true
```
- `rqt_image_view` 창에 드론 시점 + 초록 박스(불 탐지)가 보임.
- 터미널에 `STATE: SEARCH -> APPROACH -> SPRAY -> DONE` 로그.
- 확인:
  ```bash
  ros2 topic echo /mission/state     # 현재 상태
  ros2 topic echo /fire_state        # 불 체력/진화여부
  ros2 topic echo /fire_target       # 탐지 결과
  ```

---

## 5. 패키지 지도 (어디를 고치면 되나)

| 패키지 | 역할 | 주요 파일 |
|--------|------|-----------|
| `firedrone_msgs` | 커스텀 메시지 | `msg/FireDetection.msg`, `msg/FireState.msg` |
| `firedrone_description` | 드론/불/월드 3D 모델 | `models/firedrone/model.sdf`, `worlds/fire_world.sdf` |
| `firedrone_perception` | 불 탐지(색→YOLO) | `fire_detector.py` |
| `firedrone_control` | 조종/분사/미션 | `drone_controller.py`, `spray_controller.py`, `mission_manager.py` |
| `firedrone_bringup` | 실행 묶음 | `launch/*.launch.py`, `config/firedrone_bridge.yaml` |

**자주 만질 곳**
- 불 색이 잘 안 잡히면 → `fire_detector` 파라미터(`hue_low/high`, `sat_min`, `val_min`).
- 접근이 너무 빠/느리면 → `drone_controller` 파라미터(`k_yaw`, `k_alt`, `forward_speed`).
- 진화 속도 → `spray_controller`의 `extinguish_rate`.

---

## 6. ⚠️ 설치 후 1차 검증에서 손볼 가능성이 높은 곳

코드는 작성됐지만 ROS2/Gazebo가 없는 상태로 만든 부분이라, 설치 후 실제 실행하며 아래를 맞춰야 할 수 있어요(정상 과정입니다):

1. **카메라 gz 토픽 이름**: 실행 중 `gz topic -l`로 실제 이름 확인 후
   `config/firedrone_bridge.yaml`의 `gz_topic_name`(`/camera`, `/camera_info`) 조정.
2. **VelocityControl 동작**: 드론이 명령대로 움직이는지, 중력 끔이 잘 먹는지.
3. **particle_emitter 토글 토픽**: 물줄기 on/off가 `/spray`로 되는지(`/model/firedrone/water_jet/cmd`).
4. **gz 시스템 플러그인 파일명**: Harmonic 버전에 따라 이름 미세차이 가능.

이 4가지는 설치 후 제가(또는 함께) 실행 로그를 보며 빠르게 수정합니다.

---

## 7. 다음 (로드맵)
- Phase 5: 보유한 **YOLOv5 연기모델**로 `fire_detector` 교체(인터페이스 동일 → 다른 코드 무수정).
- 이후: 비행 역학(PX4 SITL), 호스/물 물리, 연소 모델 등.
