#include "recycle_mission/mission_logic.hpp"

#include <cstdio>

#include <algorithm>
#include <cmath>
#include <limits>

namespace recycle_mission
{

double wrap_angle(double a) { return std::atan2(std::sin(a), std::cos(a)); }

double distance(const Vec2 & a, const Vec2 & b) { return std::hypot(a.x - b.x, a.y - b.y); }

Vec2 position(const Pose2d & p) { return {p.x, p.y}; }

Vec2 to_world(const Pose2d & p, const Vec2 & v)
{
  const double c = std::cos(p.yaw), s = std::sin(p.yaw);
  return {p.x + c * v.x - s * v.y, p.y + s * v.x + c * v.y};
}

Vec2 to_local(const Pose2d & p, const Vec2 & w)
{
  const double c = std::cos(p.yaw), s = std::sin(p.yaw);
  const double dx = w.x - p.x, dy = w.y - p.y;
  return {c * dx + s * dy, -s * dx + c * dy};
}

namespace
{
double bearing(const Pose2d & from, const Vec2 & to)
{
  const double dx = to.x - from.x, dy = to.y - from.y;
  // 같은 점이면 현재 방향 유지
  return (std::hypot(dx, dy) < 1e-9) ? from.yaw : std::atan2(dy, dx);
}
}  // namespace

Pose2d standoff_pose(const Pose2d & robot, const Vec2 & object, double standoff)
{
  const double th = bearing(robot, object);
  return {object.x - standoff * std::cos(th), object.y - standoff * std::sin(th), th};
}

Pose2d grasp_pose(const Pose2d & robot, const Vec2 & object, const Vec2 & cell)
{
  const double th = bearing(robot, object);
  const double c = std::cos(th), s = std::sin(th);
  return {object.x - (c * cell.x - s * cell.y), object.y - (s * cell.x + c * cell.y), th};
}

Pose2d pre_pose(const Pose2d & goal, double back)
{
  return {goal.x - back * std::cos(goal.yaw), goal.y - back * std::sin(goal.yaw), goal.yaw};
}

Pose2d verify_pose(const Pose2d & robot, const Vec2 & object, double min_dist, double max_dist)
{
  const double d = distance(position(robot), object);
  if (d >= min_dist && d <= max_dist) {
    return {robot.x, robot.y, bearing(robot, object)};
  }
  const double r = d < min_dist ? min_dist : max_dist;
  // 물체→차체 방향 (같은 점이면 현재 방향의 반대쪽으로 물러남)
  const double away = d < 1e-9 ? robot.yaw + M_PI : std::atan2(robot.y - object.y, robot.x - object.x);
  return {object.x + r * std::cos(away), object.y + r * std::sin(away), wrap_angle(away + M_PI)};
}

// ---------- 관측 ----------
double Cluster::std_xy() const
{
  const Vec2 m = mean();
  const double vx = std::max(0.0, sxx / n - m.x * m.x);
  const double vy = std::max(0.0, syy / n - m.y * m.y);
  return std::sqrt(vx + vy);
}

void ObservationMerger::add(const Observation & o)
{
  Cluster * best = nullptr;
  double best_d = radius_;
  for (auto & c : clusters_) {
    if (c.cls != o.cls) {
      continue;
    }
    const double d = distance(c.mean(), {o.x, o.y});
    if (d <= best_d) {
      best_d = d;
      best = &c;
    }
  }
  if (best == nullptr) {
    clusters_.push_back(Cluster{});
    best = &clusters_.back();
    best->cls = o.cls;
  }
  best->sx += o.x;
  best->sy += o.y;
  best->sz += o.z;
  best->sxx += o.x * o.x;
  best->syy += o.y * o.y;
  best->score_sum += o.score;
  best->max_score = std::max(best->max_score, o.score);
  ++best->n;
}

std::optional<MeanStd> mean_std(const std::vector<Observation> & obs)
{
  if (obs.empty()) {
    return std::nullopt;
  }
  MeanStd r;
  for (const auto & o : obs) {
    r.mean.x += o.x;
    r.mean.y += o.y;
    r.z += o.z;
  }
  const double n = static_cast<double>(obs.size());
  r.mean.x /= n;
  r.mean.y /= n;
  r.z /= n;
  double v = 0.0;
  for (const auto & o : obs) {
    v += (o.x - r.mean.x) * (o.x - r.mean.x) + (o.y - r.mean.y) * (o.y - r.mean.y);
  }
  r.std = std::sqrt(v / n);
  return r;
}

std::optional<Observation> nearest_match(
  const std::vector<Observation> & frame, const std::string & cls, const Vec2 & near, double radius)
{
  std::optional<Observation> best;
  double best_d = radius;
  for (const auto & o : frame) {
    if (o.cls != cls) {
      continue;
    }
    const double d = distance(near, {o.x, o.y});
    if (d <= best_d) {
      best_d = d;
      best = o;
    }
  }
  return best;
}

// ---------- 재시도 ----------
int RetryBook::record_failure(const std::string & cls, const Vec2 & p)
{
  for (auto & e : entries_) {
    if (e.cls == cls && distance(e.p, p) <= radius_) {
      e.p = p;  // 최근 위치로 갱신
      return ++e.count;
    }
  }
  entries_.push_back({cls, p, 1});
  return 1;
}

int RetryBook::failures(const std::string & cls, const Vec2 & p) const
{
  for (const auto & e : entries_) {
    if (e.cls == cls && distance(e.p, p) <= radius_) {
      return e.count;
    }
  }
  return 0;
}

void RetryBook::exclude(const std::string & cls, const Vec2 & p)
{
  constexpr int kExcluded = 1 << 20;
  for (auto & e : entries_) {
    if (e.cls == cls && distance(e.p, p) <= radius_) {
      e.count = kExcluded;
      return;
    }
  }
  entries_.push_back({cls, p, kExcluded});
}

double path_length(const std::vector<Vec2> & pts)
{
  double len = 0.0;
  for (std::size_t i = 1; i < pts.size(); ++i) {
    len += distance(pts[i - 1], pts[i]);
  }
  return len;
}

std::optional<std::size_t> nearest_station(
  const std::vector<std::optional<double>> & path_len, const std::vector<double> & straight)
{
  std::optional<std::size_t> by_path, by_line;
  for (std::size_t i = 0; i < straight.size(); ++i) {
    if (i < path_len.size() && path_len[i] && (!by_path || *path_len[i] < *path_len[*by_path])) {
      by_path = i;
    }
    if (!by_line || straight[i] < straight[*by_line]) {
      by_line = i;
    }
  }
  return by_path ? by_path : by_line;
}

bool vlm_allows(bool accepted, const std::string & answer, const std::string & cls,
  const std::vector<std::string> & only)
{
  if (!accepted || answer == "error") {
    return false;
  }
  return only.empty() || answer == cls;
}

std::optional<std::size_t> select_target(
  const std::vector<Cluster> & clusters, const Pose2d & robot, const SelectParams & p, const RetryBook & retries)
{
  std::optional<std::size_t> best;
  double best_d = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < clusters.size(); ++i) {
    const Cluster & c = clusters[i];
    if (!p.classes.empty() && std::find(p.classes.begin(), p.classes.end(), c.cls) == p.classes.end()) {
      continue;
    }
    if (c.n < p.min_observations || c.mean_score() < p.min_score) {
      continue;
    }
    if (retries.failures(c.cls, c.mean()) > p.max_retries) {
      continue;
    }
    const double d = distance(position(robot), c.mean());
    if (d > p.max_distance || d >= best_d) {
      continue;
    }
    best_d = d;
    best = i;
  }
  return best;
}

// ---------- 이동 ----------
const char * to_string(GoToPhase p)
{
  switch (p) {
    case GoToPhase::ROTATE_TO_PATH: return "rotate_to_path";
    case GoToPhase::DRIVE: return "drive";
    case GoToPhase::ROTATE_FINAL: return "rotate_final";
    case GoToPhase::DONE: return "done";
  }
  return "?";
}

namespace
{
double clamp_abs(double v, double hi) { return std::clamp(v, -hi, hi); }

Twist2d rotate_cmd(double err, const GoToParams & p)
{
  double w = clamp_abs(p.k_angular * err, p.max_angular);
  if (std::abs(w) < p.min_angular) {
    w = std::copysign(std::min(p.min_angular, p.max_angular), err);
  }
  return {0.0, w};
}

GoToStep arrived(const Pose2d & cur, const Pose2d & goal, const GoToParams & p)
{
  if (!p.final_yaw) {
    return {{}, GoToPhase::DONE};
  }
  const double err = wrap_angle(goal.yaw - cur.yaw);
  if (std::abs(err) < p.yaw_tolerance) {
    return {{}, GoToPhase::DONE};
  }
  return {rotate_cmd(err, p), GoToPhase::ROTATE_FINAL};
}
}  // namespace

GoToStep goto_step(GoToPhase phase, const Pose2d & cur, const Pose2d & goal, const GoToParams & p)
{
  const double dx = goal.x - cur.x, dy = goal.y - cur.y;
  const double dist = std::hypot(dx, dy);
  switch (phase) {
    case GoToPhase::DONE:
      return {{}, GoToPhase::DONE};
    case GoToPhase::ROTATE_FINAL:
      return arrived(cur, goal, p);
    case GoToPhase::ROTATE_TO_PATH: {
        if (dist < p.position_tolerance) {
          return arrived(cur, goal, p);
        }
        const double err = wrap_angle(std::atan2(dy, dx) - cur.yaw);
        if (std::abs(err) >= p.yaw_tolerance) {
          return {rotate_cmd(err, p), GoToPhase::ROTATE_TO_PATH};
        }
        [[fallthrough]];
      }
    case GoToPhase::DRIVE: {
        if (dist < p.position_tolerance) {
          return arrived(cur, goal, p);
        }
        const double err = wrap_angle(std::atan2(dy, dx) - cur.yaw);
        const double along = dist * std::cos(err);
        if (along <= 0.0) {
          // 지나쳤다. 조금이면 도착으로, 많이면 다시 돌아서 간다.
          if (dist < 3.0 * p.position_tolerance) {
            return arrived(cur, goal, p);
          }
          return {rotate_cmd(err, p), GoToPhase::ROTATE_TO_PATH};
        }
        if (std::abs(err) > p.heading_tolerance) {
          return {rotate_cmd(err, p), GoToPhase::ROTATE_TO_PATH};
        }
        const double v = std::clamp(p.k_linear * along, std::min(p.min_linear, p.max_linear), p.max_linear);
        // 가까우면 방위가 불안정하므로 방향 보정을 끈다
        const double w = dist > 0.05 ? clamp_abs(p.k_angular * err, p.max_angular) : 0.0;
        return {{v, w}, GoToPhase::DRIVE};
      }
  }
  return {{}, GoToPhase::DONE};
}

GoToStep reverse_step(const Pose2d & cur, const Pose2d & goal, const GoToParams & p)
{
  // goal 은 뒤쪽: 남은 거리 = (cur − goal) 의 goal 방향 성분
  const double remain = (cur.x - goal.x) * std::cos(goal.yaw) + (cur.y - goal.y) * std::sin(goal.yaw);
  if (remain < p.position_tolerance) {
    return {{}, GoToPhase::DONE};
  }
  const double v = -std::clamp(p.k_linear * remain, std::min(p.min_linear, p.max_linear), p.max_linear);
  const double w = clamp_abs(p.k_angular * wrap_angle(goal.yaw - cur.yaw), p.max_angular);
  return {{v, w}, GoToPhase::DRIVE};
}

double sector_min_range(
  const std::vector<float> & ranges, double angle_min, double angle_increment, double range_min,
  double range_max, double half_angle, double yaw_offset)
{
  double best = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < ranges.size(); ++i) {
    const double r = ranges[i];
    if (!std::isfinite(r) || r < range_min || r > range_max) {
      continue;
    }
    const double a = wrap_angle(angle_min + static_cast<double>(i) * angle_increment + yaw_offset);
    if (std::abs(a) <= half_angle) {
      best = std::min(best, r);
    }
  }
  return best;
}

// ---------- 상태 ----------
const char * to_string(State s)
{
  switch (s) {
    case State::IDLE: return "IDLE";
    case State::SEARCH: return "SEARCH";
    case State::STANDOFF: return "STANDOFF";
    case State::REOBSERVE: return "REOBSERVE";
    case State::FINAL_MOVE: return "FINAL_MOVE";
    case State::PICK: return "PICK";
    case State::TO_BIN: return "TO_BIN";
    case State::PLACE: return "PLACE";
    case State::VERIFY: return "VERIFY";
    case State::RECOVER: return "RECOVER";
    case State::DONE: return "DONE";
    case State::CONFIG_ERROR: return "CONFIG_ERROR";
  }
  return "?";
}

std::optional<StationGrasp> station_grasp_pose(
  const Vec2 & item, const Vec2 & stand, double heading, double stand_half, double wheel_clear,
  double y_min, double y_reach, double depth, double grasp_x, std::string * why)
{
  const double c = std::cos(heading), s = std::sin(heading);
  const Vec2 left{-s, c};
  const double toward_robot = -((item.x - stand.x) * left.x + (item.y - stand.y) * left.y);
  const double y = std::max(y_min, wheel_clear + stand_half - toward_robot);
  if (y + depth > y_reach) {
    if (why) {
      char buf[128];
      std::snprintf(buf, sizeof(buf), "물체가 받침대 안쪽 깊이 있어 팔이 닿지 않음 (EE y %.3f > %.3f)", y + depth, y_reach);
      *why = buf;
    }
    return std::nullopt;
  }
  StationGrasp g;
  g.y = y;
  g.robot = Pose2d{item.x - (c * grasp_x - s * y), item.y - (s * grasp_x + c * y), heading};
  return g;
}

State next_state(State s, bool ok, bool target_found, bool cycle_limit_reached)
{
  switch (s) {
    case State::IDLE: return ok ? State::SEARCH : State::IDLE;
    case State::DONE: return ok ? State::SEARCH : State::DONE;
    case State::CONFIG_ERROR: return State::CONFIG_ERROR;
    case State::RECOVER: return ok ? (cycle_limit_reached ? State::DONE : State::SEARCH) : State::IDLE;
    default: break;
  }
  if (!ok) {
    return State::RECOVER;
  }
  switch (s) {
    case State::SEARCH: return target_found ? State::STANDOFF : State::DONE;
    case State::STANDOFF: return State::REOBSERVE;
    case State::REOBSERVE: return State::FINAL_MOVE;
    case State::FINAL_MOVE: return State::PICK;
    case State::PICK: return State::TO_BIN;
    case State::TO_BIN: return State::PLACE;
    case State::PLACE: return State::VERIFY;
    case State::VERIFY: return cycle_limit_reached ? State::DONE : State::SEARCH;
    default: return State::RECOVER;
  }
}

}  // namespace recycle_mission
