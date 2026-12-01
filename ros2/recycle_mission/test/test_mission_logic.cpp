// 미션 순수 로직 검사 (ROS 없음).
#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "recycle_mission/cycle_log.hpp"
#include "recycle_mission/mission_logic.hpp"

using namespace recycle_mission;

TEST(Geometry, GraspPosePutsObjectOnCell)
{
  const Pose2d robot{0.3, -0.2, 1.0};
  const Vec2 obj{1.2, 0.7};
  const Vec2 cell{-0.06, 0.215};
  const Pose2d g = grasp_pose(robot, obj, cell);
  const Vec2 local = to_local(g, obj);
  EXPECT_NEAR(local.x, cell.x, 1e-9);
  EXPECT_NEAR(local.y, cell.y, 1e-9);
  // 방향 = 현재 위치→물체 방위
  EXPECT_NEAR(g.yaw, std::atan2(0.9, 0.9), 1e-9);
}

TEST(Geometry, StandoffAndPre)
{
  const Pose2d robot{0, 0, 0};
  const Pose2d s = standoff_pose(robot, {2.0, 0.0}, 0.55);
  EXPECT_NEAR(s.x, 1.45, 1e-9);
  EXPECT_NEAR(s.y, 0.0, 1e-9);
  EXPECT_NEAR(s.yaw, 0.0, 1e-9);
  const Pose2d pre = pre_pose({1.0, 1.0, M_PI / 2}, 0.4);
  EXPECT_NEAR(pre.x, 1.0, 1e-9);
  EXPECT_NEAR(pre.y, 0.6, 1e-9);
}

TEST(Geometry, FinalApproachKeepsObjectBesideBody)
{
  // 대기점에서 pre → grasp 직진 구간 동안 물체가 차체 중심선에서 cell.y 만큼 옆에 있어야 한다
  const Vec2 obj{1.0, 0.0};
  const Pose2d s = standoff_pose({0, 0, 0}, obj, 0.55);
  const Vec2 cell{-0.06, 0.215};
  const Pose2d g = grasp_pose(s, obj, cell);
  const Pose2d pre = pre_pose(g, 0.4);
  EXPECT_NEAR(to_local(pre, obj).y, cell.y, 1e-9);
  EXPECT_NEAR(to_local(pre, obj).x, cell.x + 0.4, 1e-9);
  EXPECT_GT(distance(position(s), position(pre)), 0.1);
}

TEST(Geometry, VerifyPose)
{
  const Vec2 obj{1.0, 0.0};
  // 충분히 멀면 제자리에서 바라보기
  Pose2d v = verify_pose({0.0, 0.0, 2.0}, obj, 0.5, 2.0);
  EXPECT_NEAR(v.x, 0.0, 1e-9);
  EXPECT_NEAR(v.yaw, 0.0, 1e-9);
  // 너무 가까우면 0.5 m 지점으로
  v = verify_pose({0.8, 0.0, 0.0}, obj, 0.5, 2.0);
  EXPECT_NEAR(v.x, 0.5, 1e-9);
  EXPECT_NEAR(v.yaw, 0.0, 1e-9);
  // 너무 멀면 2.0 m 지점으로
  v = verify_pose({1.0, 5.0, 0.0}, obj, 0.5, 2.0);
  EXPECT_NEAR(v.y, 2.0, 1e-9);
  EXPECT_NEAR(v.yaw, -M_PI / 2, 1e-9);
}

TEST(Observations, MergeByClassAndRadius)
{
  ObservationMerger m(0.1);
  m.add({"can", 1.00, 0.00, 0.03, 0.9});
  m.add({"can", 1.04, 0.02, 0.03, 0.7});
  m.add({"pet", 1.02, 0.01, 0.03, 0.9});  // 같은 자리라도 다른 클래스
  m.add({"can", 1.50, 0.00, 0.03, 0.9});  // 멀리
  ASSERT_EQ(m.clusters().size(), 3u);
  const Cluster & c = m.clusters()[0];
  EXPECT_EQ(c.n, 2u);
  EXPECT_NEAR(c.mean().x, 1.02, 1e-9);
  EXPECT_NEAR(c.mean().y, 0.01, 1e-9);
  EXPECT_NEAR(c.mean_score(), 0.8, 1e-9);
  EXPECT_NEAR(c.std_xy(), std::sqrt(0.02 * 0.02 + 0.01 * 0.01), 1e-9);
}

TEST(Observations, MeanStdAndMatch)
{
  std::vector<Observation> obs{{"can", 1.0, 0.0, 0.0, 1}, {"can", 1.02, 0.0, 0.0, 1}};
  const auto ms = mean_std(obs);
  ASSERT_TRUE(ms);
  EXPECT_NEAR(ms->mean.x, 1.01, 1e-9);
  EXPECT_NEAR(ms->std, 0.01, 1e-9);
  EXPECT_FALSE(mean_std({}));

  std::vector<Observation> frame{{"can", 2.0, 0, 0, 1}, {"pet", 1.0, 0, 0, 1}, {"can", 1.05, 0, 0, 1}};
  auto hit = nearest_match(frame, "can", {1.0, 0.0}, 0.12);
  ASSERT_TRUE(hit);
  EXPECT_NEAR(hit->x, 1.05, 1e-9);
  EXPECT_FALSE(nearest_match(frame, "carton", {1.0, 0.0}, 0.12));
}

TEST(Observations, SelectNearestPassingTarget)
{
  ObservationMerger m(0.1);
  for (int i = 0; i < 5; ++i) {
    m.add({"can", 2.0, 0.0, 0, 0.9});     // 0: 멀지만 통과
    m.add({"pet", 0.8, 0.0, 0, 0.3});     // 1: 가깝지만 score 낮음
  }
  m.add({"carton", 0.5, 0.0, 0, 0.9});    // 2: 관측 1회
  for (int i = 0; i < 3; ++i) {
    m.add({"can", 1.0, 1.0, 0, 0.8});     // 3: 통과, 더 가까움
  }
  SelectParams sp;
  sp.classes = {"can", "pet", "carton"};
  RetryBook rb(0.15);
  auto idx = select_target(m.clusters(), {0, 0, 0}, sp, rb);
  ASSERT_TRUE(idx);
  EXPECT_EQ(*idx, 3u);

  // 3 번을 max_retries 초과로 실패시키면 0 번
  for (int i = 0; i <= sp.max_retries; ++i) {
    rb.record_failure("can", {1.02, 1.0});
  }
  idx = select_target(m.clusters(), {0, 0, 0}, sp, rb);
  ASSERT_TRUE(idx);
  EXPECT_EQ(*idx, 0u);

  // 허용 클래스 밖이면 제외, 거리 초과도 제외
  sp.classes = {"pet"};
  EXPECT_FALSE(select_target(m.clusters(), {0, 0, 0}, sp, rb));
  sp.classes = {};
  sp.max_distance = 1.0;
  EXPECT_FALSE(select_target(m.clusters(), {0, 0, 0}, sp, rb));
}

TEST(Observations, RetryBook)
{
  RetryBook rb(0.15);
  EXPECT_EQ(rb.record_failure("can", {1, 0}), 1);
  EXPECT_EQ(rb.record_failure("can", {1.1, 0}), 2);
  EXPECT_EQ(rb.record_failure("pet", {1, 0}), 1);
  EXPECT_EQ(rb.failures("can", {1.1, 0.05}), 2);
  EXPECT_EQ(rb.failures("can", {3, 0}), 0);
}

// 단순 유니사이클 적분으로 P 제어가 목표에 수렴하고 속도 한계를 지키는지
Pose2d simulate(Pose2d cur, const Pose2d & goal, const GoToParams & p, GoToPhase phase, int & steps,
  bool & drove_backward)
{
  const double dt = 0.05;
  drove_backward = false;
  for (steps = 0; steps < 4000 && phase != GoToPhase::DONE; ++steps) {
    const GoToStep st = goto_step(phase, cur, goal, p);
    EXPECT_LE(std::abs(st.cmd.v), p.max_linear + 1e-12);
    EXPECT_LE(std::abs(st.cmd.w), p.max_angular + 1e-12);
    drove_backward |= st.cmd.v < 0;
    phase = st.phase;
    cur.x += st.cmd.v * std::cos(cur.yaw) * dt;
    cur.y += st.cmd.v * std::sin(cur.yaw) * dt;
    cur.yaw = wrap_angle(cur.yaw + st.cmd.w * dt);
  }
  return cur;
}

TEST(Motion, GoToConverges)
{
  GoToParams p;
  const Pose2d goals[] = {{1.0, 0.5, 1.0}, {-0.5, -0.3, 3.0}, {0.0, 0.0, -2.0}, {0.3, 0.0, 0.0}};
  for (const auto & goal : goals) {
    int steps = 0;
    bool back = false;
    const Pose2d end = simulate({0, 0, 0}, goal, p, GoToPhase::ROTATE_TO_PATH, steps, back);
    EXPECT_LT(steps, 4000);
    EXPECT_FALSE(back) << "후진 금지";
    EXPECT_LT(distance(position(end), position(goal)), p.position_tolerance * 1.5);
    EXPECT_LT(std::abs(wrap_angle(end.yaw - goal.yaw)), p.yaw_tolerance);
  }
}

TEST(Motion, RotateOnlyAndPhases)
{
  GoToParams p;
  // 회전만: 위치는 바뀌지 않음
  int steps = 0;
  bool back = false;
  const Pose2d end = simulate({1, 1, 0}, {5, 5, 0.5}, p, GoToPhase::ROTATE_FINAL, steps, back);
  EXPECT_NEAR(end.x, 1.0, 1e-12);
  EXPECT_NEAR(end.yaw, 0.5, p.yaw_tolerance);
  // 목표가 옆이면 먼저 제자리 회전 (선속 0)
  const GoToStep st = goto_step(GoToPhase::ROTATE_TO_PATH, {0, 0, 0}, {0, 1, 0}, p);
  EXPECT_EQ(st.phase, GoToPhase::ROTATE_TO_PATH);
  EXPECT_EQ(st.cmd.v, 0.0);
  EXPECT_GT(st.cmd.w, 0.0);
  // 이미 방향이 맞으면 곧바로 직진
  const GoToStep d = goto_step(GoToPhase::ROTATE_TO_PATH, {0, 0, 0}, {1, 0, 0}, p);
  EXPECT_TRUE(d.driving());
  EXPECT_NEAR(d.cmd.v, p.max_linear, 1e-12);
  // 최소 각속 보장
  const GoToStep small = goto_step(GoToPhase::ROTATE_FINAL, {0, 0, 0}, {0, 0, 0.04}, p);
  EXPECT_NEAR(small.cmd.w, p.min_angular, 1e-12);
}

TEST(Select, NearestStation)
{
  EXPECT_NEAR(path_length({{0, 0}, {3, 0}, {3, 4}}), 7.0, 1e-12);
  EXPECT_EQ(path_length({{1, 1}}), 0.0);
  // 직선으로는 1 번이 가깝지만 벽을 돌아가 경로가 더 길면 0 번
  EXPECT_EQ(*nearest_station({6.0, 9.0}, {5.0, 3.0}), 0u);
  // 경로 계획이 실패한 후보는 뒤로
  EXPECT_EQ(*nearest_station({std::nullopt, 9.0}, {1.0, 3.0}), 1u);
  // 경로가 하나도 없으면 직선거리
  EXPECT_EQ(*nearest_station({std::nullopt, std::nullopt}, {4.0, 3.0}), 1u);
  EXPECT_FALSE(nearest_station({}, {}));
}

TEST(Select, VlmAllows)
{
  // 전부 수거: vlm_verifier 판정만 따른다 (enforce 꺼짐 → 답이 달라도 accepted)
  EXPECT_TRUE(vlm_allows(true, "other", "can", {}));
  EXPECT_FALSE(vlm_allows(false, "other", "can", {}));
  // 대상 지정 수거: 답이 요청 종류와 같아야
  EXPECT_TRUE(vlm_allows(true, "pet", "pet", {"pet"}));
  EXPECT_FALSE(vlm_allows(true, "can", "pet", {"pet"}));
  EXPECT_FALSE(vlm_allows(true, "other", "pet", {"pet"}));
  // 판단 불가는 언제나 집지 않음
  EXPECT_FALSE(vlm_allows(true, "error", "pet", {}));
  EXPECT_FALSE(vlm_allows(true, "error", "pet", {"pet"}));
}

TEST(Motion, ReverseStraight)
{
  GoToParams p;
  // 0.4 m 뒤 목표: 회전 없이 후진만, 방향 유지
  Pose2d cur{1.0, 2.0, 0.5};
  const Pose2d goal{1.0 - 0.4 * std::cos(0.5), 2.0 - 0.4 * std::sin(0.5), 0.5};
  int steps = 0;
  for (; steps < 4000; ++steps) {
    const GoToStep st = reverse_step(cur, goal, p);
    if (st.phase == GoToPhase::DONE) {
      break;
    }
    EXPECT_LT(st.cmd.v, 0.0);
    EXPECT_LE(std::abs(st.cmd.v), p.max_linear + 1e-12);
    cur.x += st.cmd.v * std::cos(cur.yaw) * 0.05;
    cur.y += st.cmd.v * std::sin(cur.yaw) * 0.05;
    cur.yaw = wrap_angle(cur.yaw + st.cmd.w * 0.05);
  }
  EXPECT_LT(steps, 4000);
  EXPECT_LT(distance(position(cur), position(goal)), p.position_tolerance * 1.5);
  EXPECT_NEAR(cur.yaw, 0.5, 1e-9);
  // 이미 목표선 뒤면 바로 끝
  EXPECT_EQ(reverse_step({0, 0, 0}, {0.1, 0, 0}, p).phase, GoToPhase::DONE);
}

TEST(Scan, FrontSector)
{
  // -pi..pi, 1 도 간격
  std::vector<float> r(360, 5.0f);
  const double amin = -M_PI, inc = 2 * M_PI / 360;
  auto idx = [&](double deg) {return static_cast<size_t>(std::lround((deg * M_PI / 180 - amin) / inc));};
  r[idx(40)] = 0.2f;   // 섹터 밖
  EXPECT_NEAR(sector_min_range(r, amin, inc, 0.1, 10, 30 * M_PI / 180), 5.0, 1e-6);
  r[idx(-10)] = 0.3f;  // 섹터 안
  EXPECT_NEAR(sector_min_range(r, amin, inc, 0.1, 10, 30 * M_PI / 180), 0.3, 1e-6);
  r[idx(5)] = 0.05f;   // range_min 미만은 무시
  r[idx(0)] = std::numeric_limits<float>::infinity();
  EXPECT_NEAR(sector_min_range(r, amin, inc, 0.1, 10, 30 * M_PI / 180), 0.3, 1e-6);
  // yaw_offset: 스캐너가 뒤를 0 으로 쓰면 +pi
  std::vector<float> r2(360, 5.0f);
  r2[idx(179)] = 0.2f;
  EXPECT_NEAR(sector_min_range(r2, amin, inc, 0.1, 10, 10 * M_PI / 180, M_PI), 0.2, 1e-6);
}

TEST(StateMachine, HappyPathAndFailures)
{
  State s = State::IDLE;
  const State seq[] = {State::SEARCH, State::STANDOFF, State::REOBSERVE, State::FINAL_MOVE, State::PICK,
    State::TO_BIN, State::PLACE, State::VERIFY, State::SEARCH};
  for (State want : seq) {
    s = next_state(s, true);
    EXPECT_EQ(s, want);
  }
  EXPECT_EQ(next_state(State::SEARCH, true, false), State::DONE);
  EXPECT_EQ(next_state(State::VERIFY, true, true, true), State::DONE);
  for (State x : {State::SEARCH, State::STANDOFF, State::REOBSERVE, State::FINAL_MOVE, State::PICK,
      State::TO_BIN, State::PLACE, State::VERIFY})
  {
    EXPECT_EQ(next_state(x, false), State::RECOVER) << to_string(x);
  }
  EXPECT_EQ(next_state(State::RECOVER, true), State::SEARCH);
  EXPECT_EQ(next_state(State::RECOVER, true, true, true), State::DONE);
  EXPECT_EQ(next_state(State::RECOVER, false), State::IDLE);
  EXPECT_EQ(next_state(State::CONFIG_ERROR, true), State::CONFIG_ERROR);
  EXPECT_EQ(next_state(State::DONE, true), State::SEARCH);
}

TEST(CycleLog, JsonLine)
{
  EXPECT_EQ(json_escape("a\"b\\c\n"), "a\\\"b\\\\c\\n");
  CycleRecord r;
  r.cycle = 3;
  r.cls = "can";
  r.x = 1.0;
  r.start = 10.0;
  r.end = 25.5;
  r.reason = "PICK: 빈손";
  r.stages.push_back({"SEARCH", 10.0, 12.0, "ok", ""});
  const std::string j = to_json(r);
  EXPECT_NE(j.find("\"cycle\":3"), std::string::npos);
  EXPECT_NE(j.find("\"cycle_time_s\":15.500"), std::string::npos);
  EXPECT_NE(j.find("\"result\":\"fail\""), std::string::npos);
  EXPECT_NE(j.find("\"name\":\"SEARCH\""), std::string::npos);
  EXPECT_NE(j.find("PICK: 빈손"), std::string::npos);
  EXPECT_EQ(j.find('\n'), std::string::npos);
}

TEST(RetryBookExclude, ExcludedTargetIsNotSelectedAgain)
{
  recycle_mission::RetryBook book(0.15);
  book.exclude("pet", {1.0, 0.0});
  EXPECT_GT(book.failures("pet", {1.05, 0.0}), 1000);
  EXPECT_EQ(book.failures("can", {1.0, 0.0}), 0);
}

TEST(StationGrasp, MatchesPythonRuleForRound001)
{
  // sim/p3_assets.py grasp_pose 결과 (round_001): 캔@공간2 (3.698, 5.215, 0) y 0.2849, 팩@공간1 (0.986, 5.686, 90°) y 0.336
  auto can = recycle_mission::station_grasp_pose({3.6977, 5.4994}, {3.73, 5.5}, 0.0, 0.1025, 0.183, 0.26, 0.345, 0.0, 0.0);
  ASSERT_TRUE(can);
  EXPECT_NEAR(can->robot.x, 3.6977, 1e-6);
  EXPECT_NEAR(can->robot.y, 5.2145, 1e-3);
  EXPECT_NEAR(can->y, 0.2849, 1e-3);
  auto pack = recycle_mission::station_grasp_pose({0.6495, 5.6859}, {0.7, 5.65}, M_PI / 2, 0.1025, 0.183, 0.26, 0.345,
    0.0, 0.0);
  ASSERT_TRUE(pack);
  EXPECT_NEAR(pack->robot.x, 0.986, 1e-3);
  EXPECT_NEAR(pack->robot.y, 5.6859, 1e-6);
  // 같은 물체를 파지 깊이 3 cm 로 집으려면 닿지 않는다
  std::string why;
  EXPECT_FALSE(recycle_mission::station_grasp_pose({0.6495, 5.6859}, {0.7, 5.65}, M_PI / 2, 0.1025, 0.183, 0.26, 0.345,
    0.03, 0.0, &why));
  EXPECT_NE(why.find("닿지"), std::string::npos);
}
