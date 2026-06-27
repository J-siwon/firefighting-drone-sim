# 카메라 영상에서 탐지한 화재 1건의 결과
# fire_detector 노드가 발행 -> drone_controller / mission_manager 가 구독

std_msgs/Header header        # 시간 + 좌표 프레임(보통 카메라 프레임)

bool detected                 # 이번 프레임에서 불을 찾았는가
float64 confidence            # 0.0 ~ 1.0 신뢰도

# 영상(픽셀) 좌표 기준 바운딩 박스
int32 bbox_x                  # 좌상단 x
int32 bbox_y                  # 좌상단 y
int32 bbox_width
int32 bbox_height

# 바운딩 박스 중심 픽셀
int32 center_u                # 가로(픽셀)
int32 center_v                # 세로(픽셀)

# 카메라 프레임 기준 추정 방향(단위 벡터). 깊이 모르면 방향만 사용.
geometry_msgs/Vector3 bearing
