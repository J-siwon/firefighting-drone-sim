# 화재의 현재 상태 (spray_controller 가 명중 판정 후 발행)

std_msgs/Header header

float64 health                # 100.0 = 완전 화재, 0.0 = 진화 완료
bool extinguished             # health <= 0 이면 true

geometry_msgs/Point position  # 월드 좌표 기준 불의 위치(1단계 단순화: 기지 위치)
