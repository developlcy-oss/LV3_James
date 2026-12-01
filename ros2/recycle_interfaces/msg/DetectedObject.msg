# 3D 위치가 붙은 탐지 물체. 좌표계는 DetectedObjectArray.header.frame_id.
string class_name            # can | pet | carton (config 의 class_map 결과)
string source_label          # 모델이 낸 원래 라벨 (기록용)
float32 score
geometry_msgs/Point position # ROI 깊이 중앙값으로 계산한 물체 표면 중심
float32 width_m              # bbox 폭 × 깊이 / fx (대략값)
float32 height_m             # bbox 높이 × 깊이 / fy (대략값)
int32 u_min
int32 v_min
int32 u_max
int32 v_max
