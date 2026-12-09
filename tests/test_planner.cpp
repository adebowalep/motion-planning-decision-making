// Isolated checks of the planner. Includes main.cpp so that path_planner() (the
// real per-cycle glue code) can be tested too.
#define main planner_server_main
#include "main.cpp"
#undef main

#include <cstdio>
#include <thread>

static int checks = 0, failures = 0;
#define CHECK_TRUE(cond) do { ++checks; if (!(cond)) { ++failures; \
  std::printf("  FAIL line %d: %s\n", __LINE__, #cond); } } while (0)
#define CHECK_NEAR(a, b, tol) CHECK_TRUE(std::fabs((a) - (b)) <= (tol))
static void section(const char* name) { std::printf("[%s]\n", name); }

static BehaviorPlannerFSM make_bp() {
  return BehaviorPlannerFSM(P_LOOKAHEAD_TIME, P_LOOKAHEAD_MIN, P_LOOKAHEAD_MAX,
                            P_SPEED_LIMIT, P_STOP_THRESHOLD_SPEED,
                            P_REQ_STOPPED_TIME, P_REACTION_TIME, P_MAX_ACCEL,
                            P_STOP_LINE_BUFFER);
}
static State make_state(double x, double y, double yaw) {
  State s; s.location.x = x; s.location.y = y; s.rotation.yaw = yaw; return s;
}
static std::vector<PathPoint> straight(double length, int n, double x0 = 0,
                                       double y0 = 0, double yaw = 0) {
  std::vector<PathPoint> p(n);
  for (int i = 0; i < n; ++i) {
    double s = n > 1 ? length * i / (n - 1) : 0;
    p[i] = PathPoint();
    p[i].x = x0 + s * std::cos(yaw); p[i].y = y0 + s * std::sin(yaw);
    p[i].theta = yaw; p[i].s = s;
  }
  return p;
}
// Every speed finite and >= 0; |acceleration| <= a_limit on every segment.
static bool profile_ok(const std::vector<TrajectoryPoint>& t, double a_limit) {
  for (size_t i = 0; i < t.size(); ++i) {
    if (!std::isfinite(t[i].v) || t[i].v < 0 || !std::isfinite(t[i].relative_time)) return false;
    if (i == 0) continue;
    double ds = utils::distance(t[i].path_point, t[i - 1].path_point);
    if (std::fabs(t[i].v * t[i].v - t[i - 1].v * t[i - 1].v) > 2 * a_limit * ds + 1e-6) return false;
  }
  return true;
}

static void test_lookahead() {
  section("lookahead");
  auto bp = make_bp();
  State ego;
  CHECK_NEAR(bp.get_look_ahead_distance(ego), 8.0, 1e-9);    // clamped to min
  ego.velocity.x = 6; CHECK_NEAR(bp.get_look_ahead_distance(ego), 12.0, 1e-6);  // 36/3
  ego.velocity.x = 30; CHECK_NEAR(bp.get_look_ahead_distance(ego), 20.0, 1e-9); // max
}

static void test_fsm() {
  section("FSM transitions, goal retention, zero-speed teleport, 5 s stop");
  for (double yaw : {0.0, M_PI / 2, M_PI, -2.0}) {
    auto bp = make_bp();
    bool junction = false;
    State g = bp.state_transition(State(), make_state(10, 5, yaw), junction, "none");
    CHECK_TRUE(bp.get_active_maneuver() == FOLLOW_LANE);
    CHECK_NEAR(g.velocity.x, 3.0 * std::cos(yaw), 1e-5);
    CHECK_NEAR(g.velocity.y, 3.0 * std::sin(yaw), 1e-5);
    CHECK_NEAR(g.velocity.z, 0.0, 1e-9);
  }

  auto bp = make_bp();
  const double yaw = M_PI / 3;
  bool junction = true;
  State stop = bp.state_transition(State(), make_state(10, 5, yaw), junction, "none");
  CHECK_TRUE(bp.get_active_maneuver() == DECEL_TO_STOP);
  CHECK_NEAR(stop.location.x, 10 - 0.5 * std::cos(yaw), 1e-5);
  CHECK_NEAR(stop.location.y, 5 - 0.5 * std::sin(yaw), 1e-5);
  CHECK_NEAR(utils::magnitude(stop.velocity), 0.0, 1e-9);

  // Teleporting car reports zero speed while still far away: must NOT stop.
  junction = false;
  State g = bp.state_transition(make_state(0, 0, yaw), make_state(99, 99, 0), junction, "none");
  CHECK_TRUE(bp.get_active_maneuver() == DECEL_TO_STOP);
  CHECK_NEAR(g.location.x, stop.location.x, 1e-9);  // goal retained
  CHECK_NEAR(g.location.y, stop.location.y, 1e-9);

  const double th = P_STOP_THRESHOLD_DISTANCE;
  CHECK_NEAR(th, 0.8, 1e-9);
  bp.state_transition(make_state(stop.location.x - th - 0.02, stop.location.y, 0), State(), junction, "none");
  CHECK_TRUE(bp.get_active_maneuver() == DECEL_TO_STOP);
  bp.state_transition(make_state(stop.location.x - th + 0.02, stop.location.y, 0), State(), junction, "none");
  CHECK_TRUE(bp.get_active_maneuver() == STOPPED);

  // Poll the whole time: repeated updates must not restart the timer.
  auto t0 = std::chrono::steady_clock::now();
  double elapsed = 0;
  while (bp.get_active_maneuver() == STOPPED && elapsed < 7.0) {
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    g = bp.state_transition(State(), make_state(99, 99, 0), junction, "none");
    CHECK_NEAR(g.location.x, stop.location.x, 1e-9);
    elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  }
  std::printf("  stayed STOPPED for %.2f s\n", elapsed);
  CHECK_TRUE(bp.get_active_maneuver() == FOLLOW_LANE);
  CHECK_TRUE(elapsed >= 4.99 && elapsed < 5.3);

  // A red light keeps the car stopped even after the 5 s.
  auto bp2 = make_bp();
  junction = true;
  stop = bp2.state_transition(State(), make_state(10, 0, 0), junction, "none");
  junction = false;
  bp2.state_transition(stop, State(), junction, "none");
  CHECK_TRUE(bp2.get_active_maneuver() == STOPPED);
  std::this_thread::sleep_for(std::chrono::milliseconds(5100));
  bp2.state_transition(State(), State(), junction, "Red");
  CHECK_TRUE(bp2.get_active_maneuver() == STOPPED);
  bp2.state_transition(State(), State(), junction, "Green");
  CHECK_TRUE(bp2.get_active_maneuver() == FOLLOW_LANE);
  // The timer must start when the CAR reaches the stop goal, not when the end of
  // the planned buffer does. Car far away: STOPPED is entered but the clock waits.
  {
    auto bp3 = make_bp();
    junction = true;
    State stop3 = bp3.state_transition(State(), make_state(10, 0, 0), junction, "none");
    junction = false;
    cg::Location far_car; far_car.x = stop3.location.x - 6.0; far_car.y = stop3.location.y;
    bp3.set_car_location(far_car);
    bp3.state_transition(stop3, State(), junction, "none");   // buffer end at the goal
    CHECK_TRUE(bp3.get_active_maneuver() == STOPPED);
    CHECK_TRUE(bp3.seconds_in_stopped() < 0);                 // timer not started
    std::this_thread::sleep_for(std::chrono::milliseconds(5200));
    bp3.state_transition(State(), State(), junction, "none");
    CHECK_TRUE(bp3.get_active_maneuver() == STOPPED);         // 5 s passed, car not there: no resume
    cg::Location near_car; near_car.x = stop3.location.x - 0.3; near_car.y = stop3.location.y;
    bp3.set_car_location(near_car);
    bp3.state_transition(State(), State(), junction, "none");
    CHECK_TRUE(bp3.get_active_maneuver() == STOPPED);
    double s0 = bp3.seconds_in_stopped();
    CHECK_TRUE(s0 >= 0 && s0 < 0.5);                          // started once, now
    std::this_thread::sleep_for(std::chrono::milliseconds(5100));
    bp3.state_transition(State(), State(), junction, "none");
    CHECK_TRUE(bp3.get_active_maneuver() == FOLLOW_LANE);
  }
}

static void test_served_junction() {
  section("served junction (C++ helper; the simulator has its own copy)");
  auto bp = make_bp();
  auto map = std::make_shared<cc::Map>();
  map->road.junction_start = 5; map->road.junction_end = 30;
  bool junction = false;
  bp.get_closest_waypoint_goal(make_state(0, 0, 0), map, 8.0f, junction);
  CHECK_TRUE(junction);
  junction = false;
  bp.get_closest_waypoint_goal(make_state(2, 0, 0), map, 8.0f, junction);
  CHECK_TRUE(!junction);
}

static void test_offset_goals() {
  section("symmetric lateral goals");
  CHECK_TRUE(P_NUM_PATHS % 2 == 1);
  MotionPlanner mp(P_NUM_PATHS, P_GOAL_OFFSET, P_ERR_TOLERANCE);
  for (double yaw : {0.0, M_PI / 2, M_PI, 2.5, -1.1}) {
    State goal = make_state(20, -7, yaw);
    auto goals = mp.generate_offset_goals(goal);
    CHECK_TRUE(goals.size() == P_NUM_PATHS);
    for (size_t i = 0; i < goals.size(); ++i) {
      double dx = goals[i].location.x - 20, dy = goals[i].location.y + 7;
      double along = dx * std::cos(yaw) + dy * std::sin(yaw);
      double side = -dx * std::sin(yaw) + dy * std::cos(yaw);
      CHECK_NEAR(along, 0.0, 1e-4);
      CHECK_NEAR(side, (int(i) - P_NUM_PATHS / 2) * P_GOAL_OFFSET, 1e-4);
      CHECK_NEAR(goals[i].rotation.yaw, goal.rotation.yaw, 1e-9);
    }
  }
}

static void test_spirals() {
  section("spirals: validity, frames, failed candidates");
  MotionPlanner mp(P_NUM_PATHS, P_GOAL_OFFSET, P_ERR_TOLERANCE);
  for (double yaw : {0.0, M_PI / 2, M_PI, -M_PI / 2, 0.7}) {
    for (double len : {8.0, 20.0}) {
      State ego = make_state(100, 50, yaw);
      State goal = make_state(100 + len * std::cos(yaw), 50 + len * std::sin(yaw), yaw);
      auto goals = mp.generate_offset_goals(goal);
      auto spirals = mp.generate_spirals(ego, goals);
      CHECK_TRUE(spirals.size() == goals.size());
      for (size_t i = 0; i < spirals.size() && i < goals.size(); ++i) {
        CHECK_TRUE(spirals[i].size() == P_NUM_POINTS_IN_SPIRAL);
        CHECK_NEAR(spirals[i].front().x, 100, 1e-4);
        CHECK_NEAR(spirals[i].back().x, goals[i].location.x, 0.1);
        CHECK_NEAR(spirals[i].back().y, goals[i].location.y, 0.1);
        CHECK_NEAR(std::remainder(spirals[i].back().theta - yaw, 2 * M_PI), 0.0, 0.02);
      }
    }
  }
  // Goal on top of the car: nothing valid, and no crash.
  State ego = make_state(0, 0, 0);
  CHECK_TRUE(mp.generate_spirals(ego, {ego}).empty());
  CHECK_TRUE(!mp.valid_spiral({}, ego));
}

static void test_velocity() {
  section("velocity helpers and profiles");
  VelocityProfileGenerator vg;
  vg.setup(P_TIME_GAP, P_MAX_ACCEL, P_SLOW_SPEED);
  CHECK_NEAR(vg.calc_distance(3, 0, -1.5), 3.0, 1e-9);
  CHECK_NEAR(vg.calc_distance(0, 3, 1.5), 3.0, 1e-9);
  CHECK_TRUE(std::isinf(vg.calc_distance(3, 0, 0)));
  CHECK_NEAR(vg.calc_final_speed(0, 1.5, 3), 3.0, 1e-9);
  CHECK_NEAR(vg.calc_final_speed(3, -1.5, 10), 0.0, 1e-9);       // negative disc
  CHECK_NEAR(vg.calc_final_speed(3, -1.5, 3 + 1e-12), 0.0, 1e-9); // round-off
  CHECK_NEAR(vg.calc_final_speed(2, 0, 5), 2.0, 1e-9);

  auto path = straight(8.0, P_NUM_POINTS_IN_SPIRAL);
  auto up = vg.nominal_trajectory(path, 0.0, 3.0);
  CHECK_TRUE(profile_ok(up, P_MAX_ACCEL));
  CHECK_NEAR(up.front().v, 0.0, 1e-9); CHECK_NEAR(up.back().v, 3.0, 1e-9);
  auto down = vg.nominal_trajectory(path, 5.0, 3.0);
  CHECK_TRUE(profile_ok(down, P_MAX_ACCEL)); CHECK_NEAR(down.back().v, 3.0, 1e-9);
  auto flat = vg.nominal_trajectory(path, 3.0, 3.0);
  CHECK_TRUE(profile_ok(flat, P_MAX_ACCEL)); CHECK_NEAR(flat.front().v, 3.0, 1e-9);
  auto shortp = vg.nominal_trajectory(straight(1.0, 10), 0.0, 3.0);
  CHECK_TRUE(profile_ok(shortp, P_MAX_ACCEL));
  CHECK_NEAR(shortp.back().v, std::sqrt(2 * 1.5 * 1.0), 1e-6);
  CHECK_TRUE(vg.nominal_trajectory({}, 1, 3).empty());

  for (double v0 : {0.0, 0.5, 1.0, 2.0, 3.0, 4.8}) {
    auto t = vg.decelerate_trajectory(path, v0);
    CHECK_TRUE(t.size() == path.size());
    CHECK_TRUE(profile_ok(t, P_MAX_ACCEL));
    CHECK_NEAR(t.back().v, 0.0, 1e-9);
    for (auto& p : t) CHECK_TRUE(p.v <= v0 + 1e-9);
    if (v0 * v0 / (2 * P_MAX_ACCEL) < 7.5) CHECK_NEAR(t.front().v, std::min(v0, t.front().v), 1e-9);
  }
  CHECK_NEAR(vg.decelerate_trajectory(path, 3.0).front().v, 3.0, 1e-9);
  // Not enough room (needs 3 m, has 1 m): constant 4.5 m/s^2, still ends at 0.
  auto hard = vg.decelerate_trajectory(straight(1.0, 20), 3.0);
  CHECK_NEAR(hard.front().v, 3.0, 1e-9);
  CHECK_NEAR(hard.back().v, 0.0, 1e-9);
  CHECK_TRUE(profile_ok(hard, 4.5));
  // Duplicate points, a zero-length path, one point, no points.
  auto dup = straight(4.0, 10); dup.insert(dup.begin() + 4, dup[4]);
  CHECK_TRUE(profile_ok(vg.decelerate_trajectory(dup, 2.0), P_MAX_ACCEL));
  CHECK_TRUE(profile_ok(vg.nominal_trajectory(dup, 0.0, 3.0), P_MAX_ACCEL));
  CHECK_TRUE(profile_ok(vg.decelerate_trajectory(straight(0.0, 20), 3.0), 1e12));
  CHECK_NEAR(vg.decelerate_trajectory(straight(0.0, 1), 3.0).front().v, 0.0, 1e-9);
  CHECK_TRUE(vg.decelerate_trajectory({}, 3.0).empty());
}

static void test_collision_and_cost() {
  section("circle collision, clearance and goal-distance cost");
  // Ego heading +y: its front circle is at (0, 3). Only a correct placement
  // along the heading reaches an obstacle at (0, 5.5).
  auto pose = straight(0.0, 1, 0, 0, M_PI / 2);
  CHECK_TRUE(std::isinf(cf::collision_circles_cost_spiral(pose, {make_state(0, 5.5, 0)})));
  CHECK_TRUE(std::isfinite(cf::collision_circles_cost_spiral(pose, {make_state(0, 7.5, 0)})));
  // Parallel path: circles touch at 3.0 m lateral separation.
  auto path = straight(8.0, 20);
  CHECK_TRUE(std::isinf(cf::collision_circles_cost_spiral(path, {make_state(4, 2.99, 0)})));
  CHECK_TRUE(std::isfinite(cf::collision_circles_cost_spiral(path, {make_state(4, 3.01, 0)})));
  double near_cost = cf::collision_circles_cost_spiral(path, {make_state(4, 3.5, 0)});
  CHECK_NEAR(near_cost, 0.1, 0.01);  // 0.2 * (1 - 0.5 / 1.0)
  CHECK_NEAR(cf::collision_circles_cost_spiral(path, {make_state(4, 4.5, 0)}), 0.0, 1e-9);
  CHECK_NEAR(cf::collision_circles_cost_spiral(path, {}), 0.0, 1e-9);

  State goal = make_state(8, 0, 0);
  CHECK_NEAR(cf::close_to_main_goal_cost_spiral(path, goal), 0.0, 1e-6);
  goal.location.y = 2; goal.location.z = 1;
  CHECK_NEAR(cf::close_to_main_goal_cost_spiral(path, goal), utils::logistic(std::sqrt(5.0)), 1e-6);
  CHECK_TRUE(std::isinf(cf::collision_circles_cost_spiral({}, {})));
  CHECK_TRUE(std::isinf(cf::close_to_main_goal_cost_spiral({}, goal)));
}

static void test_selection() {
  section("selection: centre preference, avoidance, all colliding, empty");
  MotionPlanner mp(P_NUM_PATHS, P_GOAL_OFFSET, P_ERR_TOLERANCE);
  State ego = make_state(0, 0, 0), goal = make_state(8, 0, 0);
  auto spirals = mp.generate_spirals(ego, mp.generate_offset_goals(goal));
  auto best = mp.get_best_spiral_idx(spirals, {}, goal);
  CHECK_TRUE(best.size() == 1 && best.back() == P_NUM_PATHS / 2);

  std::vector<State> obst = {make_state(11, 1.5, 0)};
  best = mp.get_best_spiral_idx(spirals, obst, goal);
  CHECK_TRUE(!best.empty());
  if (!best.empty()) {
    int b = best.back();
    CHECK_TRUE(std::isfinite(mp.calculate_cost(spirals[b], obst, goal)));
    CHECK_TRUE(spirals[b].back().y < 0);  // steers away from the obstacle
    CHECK_TRUE(std::find(best.begin(), best.end() - 1, P_NUM_PATHS / 2) != best.end() - 1);
    std::printf("  obstacle at y=+1.5: chose end offset %.2f m, %zu paths colliding\n",
                spirals[b].back().y, best.size() - 1);
  }
  CHECK_TRUE(mp.get_best_spiral_idx(spirals, {make_state(1, 0, 0)}, goal).empty());
  CHECK_TRUE(mp.get_best_spiral_idx({}, obst, goal).empty());
}

static void test_fallback() {
  section("main.cpp fallback: all colliding / no spirals -> hold, never crash");
  for (int mode = 0; mode < 2; ++mode) {
    std::vector<double> x = {0.0, 0.4}, y = {0.0, 0.0}, v = {3.0, 3.0};
    std::vector<std::vector<double>> sx, sy, sv;
    std::vector<int> best;
    State goal = mode == 0 ? make_state(8.4, 0, 0) : make_state(0.4, 0, 0);
    obstacles = {make_state(2, 0, 0)};
    path_planner(x, y, v, 0.0, 3.0, goal, false, "none", sx, sy, sv, best);
    CHECK_TRUE(x.size() == 20 && y.size() == 20 && v.size() == 20);
    CHECK_TRUE(best.empty() && sx.empty() && sy.empty() && sv.empty());
    for (size_t i = 2; i < x.size(); ++i) {
      CHECK_NEAR(x[i], 0.4, 1e-9); CHECK_NEAR(v[i], 0.0, 1e-9);
    }
  }
  obstacles.clear();
}


// set_obst() takes the obstacle headings the client sends. Older clients send
// none, and a mismatched list must not be half-applied.
static void test_obstacle_headings() {
  section("set_obst: obstacle headings");
  vector<State> o; bool flag = false;
  set_obst({1, 2}, {3, 4}, {0.5, 1.5}, o, flag);
  CHECK_TRUE(flag && o.size() == 2);
  CHECK_NEAR(o[0].rotation.yaw, 0.5, 1e-12);
  CHECK_NEAR(o[1].rotation.yaw, 1.5, 1e-12);
  CHECK_NEAR(o[1].location.x, 2, 1e-12);

  o.clear(); flag = false;
  set_obst({1, 2}, {3, 4}, {}, o, flag);       // old client: no headings
  CHECK_TRUE(o.size() == 2);
  CHECK_NEAR(o[0].rotation.yaw, 0.0, 1e-12);

  o.clear(); flag = false;
  set_obst({1, 2}, {3, 4}, {0.5}, o, flag);    // wrong length: ignore all
  CHECK_NEAR(o[0].rotation.yaw, 0.0, 1e-12);
  CHECK_NEAR(o[1].rotation.yaw, 0.0, 1e-12);

  // The heading matters to the collision check. The path runs along +y with
  // collision circles of radius 1.5 m (so it fills x = -1.5 .. 1.5). A car
  // centred at x = 3.5 that faces along the road keeps its circles at x = 3.5
  // (clear by 0.5 m); the same car assumed to face 0 rad spreads its circles
  // sideways to x = 2.5 .. 6.5 and its edge reaches x = 1.0, so it collides.
  vector<PathPoint> p = straight(20, 20, 0, 0, M_PI / 2);
  vector<State> sideways(1), aligned(1);
  sideways[0].location.x = 3.5; sideways[0].location.y = 10;   // heading 0 (assumed)
  aligned[0] = sideways[0]; aligned[0].rotation.yaw = M_PI / 2;
  CHECK_TRUE(cost_functions::collision_circles_cost_spiral(p, sideways) >= COLLISION);
  CHECK_TRUE(cost_functions::collision_circles_cost_spiral(p, aligned) < COLLISION);
  aligned[0].location.x = 2.9;                                  // 0.1 m inside the path's circles
  CHECK_TRUE(cost_functions::collision_circles_cost_spiral(p, aligned) >= COLLISION);
}

static void test_heading_mid_turn() {
  section("main.cpp: stationary car, buffered path already turning");
  // Buffered path: right-hand arc of radius 10 m, ending in duplicate hold
  // points. The car (reported yaw 0) is still at its start.
  const double R = 10.0;
  std::vector<double> x, y, v;
  for (int i = 0; i <= 10; ++i) {
    const double phi = 0.1 * i;
    x.push_back(R * std::sin(phi)); y.push_back(-R * (1 - std::cos(phi)));
    v.push_back(0.0);
  }
  for (int i = 0; i < 3; ++i) {
    x.push_back(x.back()); y.push_back(y.back()); v.push_back(0.0);
  }
  std::vector<std::vector<double>> sx, sy, sv;
  std::vector<int> best;
  State goal = make_state(R * std::sin(1.5), -R * (1 - std::cos(1.5)), -1.5);
  obstacles.clear();
  path_planner(x, y, v, 0.0, 0.0, goal, false, "none", sx, sy, sv, best);
  CHECK_TRUE(sx.size() >= 4);
  CHECK_TRUE(!best.empty());
}

int main() {
  test_lookahead();
  test_fsm();
  test_served_junction();
  test_offset_goals();
  test_spirals();
  test_velocity();
  test_collision_and_cost();
  test_selection();
  test_fallback();
  test_heading_mid_turn();
  test_obstacle_headings();
  std::printf("\n%d checks, %d failures\n", checks, failures);
  return failures ? 1 : 0;
}
