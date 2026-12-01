# Safety Gate 판단 기록. rosbag 으로 "원출력 → 실제 명령" 을 재현하는 데 쓴다.
std_msgs/Header header
string channel   # base | arm | gripper | estop | heartbeat
string verdict   # accept | clip | reject | stop
string reason
string request   # 들어온 명령 요약
string command   # 실제로 내보낸 명령 요약 (reject 면 비어 있음)
