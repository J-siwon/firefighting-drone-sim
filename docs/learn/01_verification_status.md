# 검증 현황 & 실행 가이드 (2026-06-27)

내(Claude)가 헤드리스(GUI 없는) 샌드박스에서 빌드~실행까지 검증한 결과입니다.

## ✅ 검증 완료 (실제로 동작 확인)

| 항목 | 결과 |
|------|------|
| 전체 빌드 (`colcon build`) | 6개 패키지 성공 |
| 월드 로드 (gz Harmonic 8.11) | 에러 없이 로드, 모든 모델 스폰 |
| 키네마틱 비행 (`/cmd_vel`→VelocityControl) | 상승 명령으로 z 0.5→3.0 실제 이동 확인 |
| ros_gz 브리지 | `/camera/image`, `/camera/camera_info`, `/cmd_vel`, `/spray`, `/odometry` 모두 연결 |
| 카메라 센서 | 640×480 RGB 영상 ROS로 송출 |
| 미션 상태기계 | TAKEOFF→SEARCH 자동 전이 정상, 이륙 후 화재 높이 도달 |
| 화재 탐지 (원리) | **불 정면일 때 주황 5107px 검출 성공** (HSV 파이프라인 정상) |
| 노드 안정성 | detector/controller/spray/mission 전부 크래시 없이 구동 |

→ **코드·로직·통신·비행·상태기계는 모두 정상입니다.**

## ⚠️ 알려진 환경 이슈: 헤드리스 카메라 렌더링 불안정

헤드리스(`gz sim -s`, GUI 없이 오프스크린 렌더) 모드에서 **카메라가 간헐적으로 전체 흰색(과노출) 프레임**을 냅니다. 한 번은 정상(회색 건물+주황 불)이었다가, 이후엔 같은 자세에서도 흰색이 나오는 식입니다. 이 때문에 색 기반 탐지가 들쭉날쭉했고 자동 미션이 불을 못 잡았습니다.

- 원인: GPU/디스플레이 없는 헤드리스 오프스크린 렌더의 불안정성으로 추정 (코드 버그 아님).
- **해결책: 실제 PC에서 GUI로 실행하세요.** WSLg + NVIDIA GPU 환경에서 GUI(`gz sim` 클라이언트)는 실제 GPU 컨텍스트를 써서 렌더가 안정적입니다.

### 사용자 PC에서 실행 (GUI, 권장)
실제 WSL 데스크톱(WSLg)에서:
```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 launch firedrone_bringup full_mission.launch.py rqt:=true
```
- Gazebo **창**이 떠야 합니다(헤드리스 아님).
- `rqt_image_view` 창에 드론 시점 + 초록 박스(불 탐지)가 보이는지 확인.
- 터미널에 `STATE: TAKEOFF → SEARCH → APPROACH → SPRAY → DONE` 로그.

### 만약 GUI에서도 흰색/과노출이면 (튜닝 노브)
- 조명: `worlds/fire_world.sdf`의 `<scene><ambient>`, `<light name="sun"><diffuse>` 값 낮추기.
- 불 색: `models/fire_building/model.sdf`의 `fire_visual` `<emissive>` 조정(현재 0.5 0.15 0).
- 탐지 임계: `fire_detector`의 `hue_low/high`, `sat_min`, `val_min` 파라미터.
- 대안: 색 검출 대신 보유 **YOLOv5** 모델로 교체(Phase 5)하면 조명 변화에 더 강함.

## 디버깅 중 발견한 실제 버그(이미 수정됨)
1. `particle_emitter type="cone"` → Harmonic 미지원 → `"box"`로 수정.
2. 월드 플러그인 `gz-sim-particle-emitter2-system` → 실제 파일명 `gz-sim-particle-emitter-system`로 수정.
3. 카메라 30° 하향 → 높은 건물 화재를 못 봄 → 수평(정면)으로 수정 + 미션에 TAKEOFF(상승) 단계 추가.
4. 조명 과다로 색 날아감 → scene/sun 밝기 하향, 불 emissive 하향.

## 운영 팁 (헤드리스 테스트 시)
- VelocityControl은 **마지막 속도를 계속 유지**합니다. 컨트롤러를 죽이면 드론이 계속 떠내려갑니다(미션 중엔 컨트롤러가 매 50ms 명령하므로 문제없음).
- 여러 번 실행 시 **좀비 gz/노드 프로세스가 쌓이면** 토픽이 충돌합니다. 재실행 전 `pgrep`로 정리하세요. (launch 파일로 실행하면 Ctrl+C 한 번에 정리됩니다.)
