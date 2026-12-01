// mission_manager 의 순수 로직 (ROS 의존 없음, gtest 대상).
// 좌표: 물체·차체 pose 는 odom, 파지 cell 은 base_footprint (x 앞, y 왼쪽).
#pragma once

#include <cstddef>
#include <optional>
#include <string>
#include <vector>

namespace recycle_mission
{

// ---------- 기하 ----------
struct Vec2
{
  double x = 0.0;
  double y = 0.0;
};

struct Pose2d
{
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
};

double wrap_angle(double a);
double distance(const Vec2 & a, const Vec2 & b);
Vec2 position(const Pose2d & p);
// p 기준 벡터 v 를 odom 으로: p + R(yaw)·v
Vec2 to_world(const Pose2d & p, const Vec2 & v);
// odom 점 w 를 p 기준으로: R(yaw)^T (w - p)
Vec2 to_local(const Pose2d & p, const Vec2 & w);

// 물체를 바라보며 standoff 만큼 떨어진 대기점. 방향 = 현재 위치→물체.
Pose2d standoff_pose(const Pose2d & robot, const Vec2 & object, double standoff);
// 물체가 base_footprint 의 cell 에 오는 차체 pose. θ = 현재 위치→물체 방위, p = o − R(θ)·cell.
Pose2d grasp_pose(const Pose2d & robot, const Vec2 & object, const Vec2 & cell);
// goal 에서 진행 방향 뒤로 back 만큼 물러난 점 (마지막 구간을 직진으로 들어가기 위함).
Pose2d pre_pose(const Pose2d & goal, double back);
// 원위치를 바라보는 pose. 거리가 [min_dist, max_dist] 안이면 제자리 회전,
// 아니면 물체→차체 방향 직선 위의 가까운 끝(min 또는 max) 지점.
Pose2d verify_pose(const Pose2d & robot, const Vec2 & object, double min_dist, double max_dist);

// ---------- 관측 병합 ----------
struct Observation
{
  std::string cls;
  double x = 0.0, y = 0.0, z = 0.0;
  double score = 0.0;
};

struct Cluster
{
  std::string cls;
  double sx = 0.0, sy = 0.0, sz = 0.0;
  double sxx = 0.0, syy = 0.0;
  double score_sum = 0.0;
  double max_score = 0.0;
  std::size_t n = 0;

  Vec2 mean() const { return {sx / n, sy / n}; }
  double mean_z() const { return sz / n; }
  double mean_score() const { return score_sum / n; }
  double std_xy() const;  // sqrt(var_x + var_y)
};

class ObservationMerger
{
public:
  explicit ObservationMerger(double merge_radius) : radius_(merge_radius) {}
  void add(const Observation & o);  // 같은 클래스·평균에서 radius 이내면 합치고, 아니면 새 묶음
  void clear() { clusters_.clear(); }
  const std::vector<Cluster> & clusters() const { return clusters_; }

private:
  double radius_;
  std::vector<Cluster> clusters_;
};

// 위치 평균과 sqrt(var_x + var_y). 빈 입력이면 nullopt.
struct MeanStd
{
  Vec2 mean;
  double z = 0.0;
  double std = 0.0;
};
std::optional<MeanStd> mean_std(const std::vector<Observation> & obs);

// 한 프레임에서 cls 이고 near 에서 radius 이내인 가장 가까운 관측
std::optional<Observation> nearest_match(
  const std::vector<Observation> & frame, const std::string & cls, const Vec2 & near, double radius);

// ---------- 재시도 기록 ----------
class RetryBook
{
public:
  explicit RetryBook(double match_radius) : radius_(match_radius) {}
  // 실패 1회 기록, 누적 횟수 반환
  int record_failure(const std::string & cls, const Vec2 & p);
  int failures(const std::string & cls, const Vec2 & p) const;
  // 재시도 없이 이번 미션에서 제외 (예: VLM 이 대상이 아니라고 판단)
  void exclude(const std::string & cls, const Vec2 & p);
  void clear() { entries_.clear(); }

private:
  struct Entry
  {
    std::string cls;
    Vec2 p;
    int count;
  };
  double radius_;
  std::vector<Entry> entries_;
};

struct SelectParams
{
  double min_score = 0.5;
  std::size_t min_observations = 3;
  double max_distance = 3.0;
  int max_retries = 2;  // 실패 횟수가 이 값을 넘으면 제외
  std::vector<std::string> classes;  // 비어 있으면 전부 허용
};

// ---------- 받침대 방문 순서 ----------
// 경로 점들의 길이 [m]
double path_length(const std::vector<Vec2> & pts);
// 다음 받침대: 후보마다 Nav2 경로 길이(없으면 nullopt = 경로 계획 실패·미응답)와 직선거리.
// 경로 길이가 있는 후보 중 가장 짧은 것. 하나도 없으면 직선거리가 가장 짧은 것. 후보가 없으면 nullopt.
std::optional<std::size_t> nearest_station(
  const std::vector<std::optional<double>> & path_len, const std::vector<double> & straight);

// VLM 답으로 집어도 되나. accepted = vlm_verifier 판정 (enforce 꺼지면 항상 true).
// 대상 지정 수거(only 가 비지 않음)에서는 답이 요청 종류 cls 와 같아야 한다. answer "error" 는 판단 불가 → false.
bool vlm_allows(bool accepted, const std::string & answer, const std::string & cls,
  const std::vector<std::string> & only);

// 조건을 통과한 묶음 중 차체에서 가장 가까운 것의 index
std::optional<std::size_t> select_target(
  const std::vector<Cluster> & clusters, const Pose2d & robot, const SelectParams & p, const RetryBook & retries);

// ---------- 이동 (회전 → 직진 → 회전, P 제어) ----------
struct Twist2d
{
  double v = 0.0;
  double w = 0.0;
};

struct GoToParams
{
  double max_linear = 0.10;
  double max_angular = 0.5;
  double min_linear = 0.02;   // 이보다 작은 명령은 바퀴가 못 움직임 (opencr 0.01 단위 절삭)
  double min_angular = 0.10;
  double k_linear = 1.0;
  double k_angular = 1.5;
  double position_tolerance = 0.02;
  double yaw_tolerance = 0.03;
  double heading_tolerance = 0.15;  // 직진 중 방향 오차가 이보다 크면 다시 제자리 회전
  bool final_yaw = true;             // false 면 위치 도착에서 끝
};

enum class GoToPhase { ROTATE_TO_PATH, DRIVE, ROTATE_FINAL, DONE };
const char * to_string(GoToPhase p);

struct GoToStep
{
  Twist2d cmd;
  GoToPhase phase;
  bool driving() const { return phase == GoToPhase::DRIVE; }  // 전방 장애물 검사 대상
};

// 한 스텝. phase 는 호출자가 보관 (처음엔 ROTATE_TO_PATH, 회전만 하려면 ROTATE_FINAL).
GoToStep goto_step(GoToPhase phase, const Pose2d & cur, const Pose2d & goal, const GoToParams & p);

// 회전 없이 똑바로 후진해 goal 을 지나는 (goal.yaw 에 수직인) 선까지. 방향은 goal.yaw 로 유지.
// 받침대 옆에서 물품을 든 채 제자리 회전하면 물품이 받침대를 쳤다 (Isaac) → 들어온 길로 물러날 때 쓴다.
// 남은 거리(goal 쪽 진행 방향 성분)가 position_tolerance 보다 작으면 DONE. 선속은 항상 0 이하.
GoToStep reverse_step(const Pose2d & cur, const Pose2d & goal, const GoToParams & p);

// ---------- LaserScan 전방 섹터 ----------
// angle(=angle_min + i·inc + yaw_offset) 이 [-half, half] 인 유효 거리 중 최솟값. 없으면 +inf.
double sector_min_range(
  const std::vector<float> & ranges, double angle_min, double angle_increment, double range_min,
  double range_max, double half_angle, double yaw_offset = 0.0);

// ---------- 상태 ----------
// ---------- stations 모드: 받침대 옆 파지 자세 ----------
// 받침대(중심 stand, 파지 때 로봇 방향 heading)가 로봇 왼쪽에 오고, 물체(item)가 base 기준 (grasp_x, y) 에 오도록.
// y = max(y_min, wheel_clear + stand_half − (물체가 받침대 중심보다 로봇 쪽으로 나온 거리)).
// y + depth 가 y_reach 를 넘으면 nullopt (팔이 닿지 않음). sim/p3_assets.py grasp_pose 와 같은 규칙.
struct StationGrasp
{
  Pose2d robot;
  double y = 0.0;
};
std::optional<StationGrasp> station_grasp_pose(
  const Vec2 & item, const Vec2 & stand, double heading, double stand_half, double wheel_clear,
  double y_min, double y_reach, double depth, double grasp_x, std::string * why = nullptr);

enum class State
{
  IDLE, SEARCH, STANDOFF, REOBSERVE, FINAL_MOVE, PICK, TO_BIN, PLACE, VERIFY, RECOVER, DONE, CONFIG_ERROR
};
const char * to_string(State s);

// 단계 결과에 따른 다음 상태.
//  - 성공: 정해진 순서. VERIFY 성공 → (cycle_limit_reached ? DONE : SEARCH). SEARCH 에서 목표 없음은 found=false.
//  - 실패: RECOVER. RECOVER 성공 → (cycle_limit_reached ? DONE : SEARCH), 실패(팔 HOME 실패) → IDLE (사람 확인).
State next_state(State s, bool ok, bool target_found = true, bool cycle_limit_reached = false);

}  // namespace recycle_mission
