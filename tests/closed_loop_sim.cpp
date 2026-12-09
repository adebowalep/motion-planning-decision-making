// Offline surrogate for simulatorAPI.py driving the real path_planner().
// It ports get_waypoint(), move() and get_data() onto an idealised STRAIGHT road.
// It is NOT CARLA: no real map, curvature, vehicle shapes, traffic lights,
// network latency or frame-rate variation.
//
// Usage: closed_loop_sim [--unguarded]
//   --unguarded  keep the original Python division (reports it instead of crashing)
#define main planner_server_main
#include "main.cpp"
#undef main

#include <cstdio>
#include <cstring>
#include <thread>

struct Pt { double x, y, yaw; };

struct Result {
  double min_gap = 1e9;       // smallest circle gap to any parked car, using the planner's obstacle model (m)
  double min_gap_true = 1e9;  // same, but with the obstacle really facing along the road (m)
  double max_lateral = 0;     // furthest from the lane centre (m)
  double final_lateral = 0, progress = 0;
  int stops = 0, holds = 0, zero_divisions = 0;
  double stopped_seconds = 0, stop_past_entry = 0, stop_lateral = 0;
  bool resumed = false;
  double max_obst_lateral[3] = {0, 0, 0};  // car's lateral offset beside each car
};

static Result run(double road_yaw, std::vector<std::array<double, 2>> cars,
                  std::vector<std::array<double, 2>> junctions, double length,
                  bool guarded, bool send_obstacle_yaw = false) {
  behavior_planner = BehaviorPlannerFSM(
      P_LOOKAHEAD_TIME, P_LOOKAHEAD_MIN, P_LOOKAHEAD_MAX, P_SPEED_LIMIT,
      P_STOP_THRESHOLD_SPEED, P_REQ_STOPPED_TIME, P_REACTION_TIME, P_MAX_ACCEL,
      P_STOP_LINE_BUFFER);
  const double fx = std::cos(road_yaw), fy = std::sin(road_yaw);  // forward
  const double rx = -fy, ry = fx;                                 // CARLA right

  // SpawnNPC(): car = spawn + offset_x * forward + offset_y * right.
  obstacles.clear();
  std::vector<State> placed;
  for (auto& c : cars) {
    State o;
    o.location.x = c[0] * fx + c[1] * rx;
    o.location.y = c[0] * fy + c[1] * ry;
    // The real client does not send obstacle headings, so the planner assumes 0.
    // The experiment below sends the true heading (parked cars face along the road).
    if (send_obstacle_yaw) o.rotation.yaw = road_yaw;
    obstacles.push_back(o);
  }

  Result res;
  std::vector<Pt> way = {{0, 0, road_yaw}};
  std::vector<double> vel = {0};
  double velocity = 0, prev_yaw = 0;
  int maneuver = 0, prev_junction = -1;
  std::vector<double> reply_x, reply_y, reply_v;
  int reply_maneuver = 0;
  bool pending = false;
  std::chrono::steady_clock::time_point stop_begin;

  for (int frame = 0; frame < 8000; ++frame) {
    if (pending) {  // get_data()
      pending = false;
      maneuver = reply_maneuver;
      size_t start = 0;
      if (way.size() > 1) {
        double closest = 1000;
        for (size_t i = 0; i < reply_x.size(); ++i) {
          double d = std::hypot(reply_x[i] - way[1].x, reply_y[i] - way[1].y);
          if (d < 0.1) { start = i ? i - 1 : 0; break; }
          if (d < closest) { start = i ? i - 1 : 0; closest = d; }
        }
      }
      for (size_t k = 0; start + k < reply_x.size(); ++k) {
        double x = reply_x[start + k], y = reply_y[start + k], v = reply_v[start + k];
        if (k >= way.size()) { way.push_back({x, y, 0}); vel.push_back(v); }
        else if (x != way[k].x || y != way[k].y) { way[k].x = x; way[k].y = y; vel[k] = v; }
      }
    } else if (way.size() < 16) {  // send request -> get_waypoint() + C++ side
      std::vector<double> x, y, v = vel;
      for (auto& p : way) { x.push_back(p.x); y.push_back(p.y); }
      double s = x.back() * fx + y.back() * fy;
      bool is_junction = false;
      State goal;
      if (!(maneuver == 2 || maneuver == 3)) {
        s += 8.0;  // distance_lookahead(0, 0): the teleported car has no velocity
        for (size_t j = 0; j < junctions.size(); ++j) {
          if (s >= junctions[j][0] && s <= junctions[j][1] && prev_junction != int(j)) {
            is_junction = true;
            prev_junction = int(j);
          }
        }
      }
      goal.location.x = s * fx;
      goal.location.y = s * fy;
      goal.rotation.yaw = road_yaw;

      std::vector<std::vector<double>> sx, sy, sv;
      std::vector<int> best;
      Maneuver before = behavior_planner.get_active_maneuver();
      std::cout.setstate(std::ios_base::failbit);  // silence planner messages
      path_planner(x, y, v, way[0].yaw, velocity, goal, is_junction, "none", sx, sy, sv, best);
      std::cout.clear();
      Maneuver after = behavior_planner.get_active_maneuver();
      if (before != STOPPED && best.empty()) ++res.holds;
      if (before == DECEL_TO_STOP && after == STOPPED) {
        stop_begin = std::chrono::steady_clock::now();
        ++res.stops;
      }
      if (before == STOPPED && after == FOLLOW_LANE) {
        res.stopped_seconds = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - stop_begin).count();
        res.resumed = true;
        // Where the car actually waited, relative to the junction entrance.
        double cs = way[0].x * fx + way[0].y * fy;
        for (auto& j : junctions)
          if (std::fabs(cs - j[0]) < 10) res.stop_past_entry = cs - j[0];
        res.stop_lateral = way[0].x * rx + way[0].y * ry;
      }
      reply_x = x; reply_y = y; reply_v = v;
      reply_maneuver = after;
      pending = true;
    }

    // move()
    if (way.size() > 1) {
      double yaw = std::atan2(way[1].y - way[0].y, way[1].x - way[0].x);
      velocity = vel[0];
      if (velocity < 0.01 || maneuver == 3) {
        yaw = prev_yaw;
        way.erase(way.begin()); vel.erase(vel.begin());
      } else {
        prev_yaw = yaw;
        double D = velocity * 0.05;
        double di = std::hypot(way[1].x - way[0].x, way[1].y - way[0].y);
        while (di < D && way.size() > 2) {
          D -= di;
          way.erase(way.begin()); vel.erase(vel.begin());
          di = std::hypot(way[1].x - way[0].x, way[1].y - way[0].y);
        }
        double ratio;
        if (di <= 1e-6) { if (!guarded || di == 0) res.zero_divisions += !guarded; ratio = 0; }
        else ratio = D / di;
        vel[0] = ratio * (vel[1] - vel[0]) + vel[0];
        way[0].x = ratio * (way[1].x - way[0].x) + way[0].x;
        way[0].y = ratio * (way[1].y - way[0].y) + way[0].y;
        yaw = std::atan2(way[1].y - way[0].y, way[1].x - way[0].x);
        if (std::hypot(way[1].x - way[0].x, way[1].y - way[0].y) <= 1e-6) yaw = prev_yaw;
      }
      way[0].yaw = yaw;
    }
    // Real time passes while stopped, because the FSM uses a wall clock.
    if (maneuver == 3) std::this_thread::sleep_for(std::chrono::microseconds(16667));

    // Measure the car pose.
    const Pt& p = way[0];
    double s = p.x * fx + p.y * fy, lat = p.x * rx + p.y * ry;
    res.progress = std::max(res.progress, s);
    res.final_lateral = lat;
    res.max_lateral = std::max(res.max_lateral, std::fabs(lat));
    for (size_t j = 0; j < obstacles.size(); ++j) {
      if (std::fabs(s - cars[j][0]) < 0.5) res.max_obst_lateral[j % 3] = lat;
      for (size_t a = 0; a < CIRCLE_OFFSETS.size(); ++a)
        for (size_t b = 0; b < CIRCLE_OFFSETS.size(); ++b) {
          double ex = p.x + CIRCLE_OFFSETS[a] * std::cos(p.yaw);
          double ey = p.y + CIRCLE_OFFSETS[a] * std::sin(p.yaw);
          double ox = obstacles[j].location.x + CIRCLE_OFFSETS[b];  // obstacle yaw is 0
          double oy = obstacles[j].location.y;
          double mox = send_obstacle_yaw ? obstacles[j].location.x + CIRCLE_OFFSETS[b] * fx : ox;
          double moy = send_obstacle_yaw ? obstacles[j].location.y + CIRCLE_OFFSETS[b] * fy : oy;
          res.min_gap = std::min(res.min_gap, std::hypot(ex - mox, ey - moy) -
                                 CIRCLE_RADII[a] - CIRCLE_RADII[b]);
          // Ground truth: parked cars face along the road.
          double tox = obstacles[j].location.x + CIRCLE_OFFSETS[b] * fx;
          double toy = obstacles[j].location.y + CIRCLE_OFFSETS[b] * fy;
          res.min_gap_true = std::min(res.min_gap_true, std::hypot(ex - tox, ey - toy) -
                                      CIRCLE_RADII[a] - CIRCLE_RADII[b]);
        }
    }
    if (res.progress > length) break;
  }
  return res;
}

int main(int argc, char** argv) {
  const bool guarded = !(argc > 1 && std::strcmp(argv[1], "--unguarded") == 0);
  const std::vector<std::array<double, 2>> cars = {{30, 1.5}, {65, -4.5}, {110, -1.5}};
  const std::vector<std::array<double, 2>> junctions = {{150, 170}, {200, 215}};
  struct Case { const char* name; double yaw; bool cars, junctions; bool send_yaw; };
  const Case cases[] = {
      // Current protocol: the client sends each obstacle's heading.
      {"unobstructed, heading 0", 0.0, false, false, true},
      {"parked cars, heading 0", 0.0, true, false, true},
      {"parked cars, heading 180", M_PI, true, false, true},
      {"parked cars, heading 90", M_PI / 2, true, false, true},
      {"parked cars, heading 270", 3 * M_PI / 2, true, false, true},
      {"parked cars, heading 45", M_PI / 4, true, false, true},
      {"two junctions, heading 0", 0.0, false, true, true},
      {"cars + junctions, heading 180", M_PI, true, true, true},
      // Legacy protocol (no heading sent, planner assumes 0). Kept to document
      // the earlier behaviour: the planner-model gap is >= 0 by construction,
      // but the true-geometry gap shown in brackets is not (heading 180), and at
      // heading 90 the cars look sideways and the planner can only stop.
      {"LEGACY no yaw, heading 0", 0.0, true, false, false},
      {"LEGACY no yaw, heading 180", M_PI, true, false, false},
      {"LEGACY no yaw, heading 90 (safe stop only)", M_PI / 2, true, false, false},
  };
  int failures = 0;
  std::printf("paths=%d points=%d stop_threshold=%.2f m%s\n", P_NUM_PATHS,
              P_NUM_POINTS_IN_SPIRAL, double(P_STOP_THRESHOLD_DISTANCE),
              guarded ? "" : " (original Python division)");
  for (const auto& c : cases) {
    const double length = c.junctions ? 240 : 135;
    Result r = run(c.yaw, c.cars ? cars : std::vector<std::array<double, 2>>{},
                   c.junctions ? junctions : std::vector<std::array<double, 2>>{},
                   length, guarded, c.send_yaw);
    const bool safety_only = c.yaw == M_PI / 2 && !c.send_yaw;  // legacy sideways-car case
    bool ok = (safety_only || r.progress > length) && r.zero_divisions == 0;
    // With the heading sent, both models agree and both must be clear. For the
    // legacy rows only the planner's own model is required to be clear.
    if (c.cars) ok = ok && r.min_gap >= 0 && (!c.send_yaw || r.min_gap_true >= 0);
    if (c.junctions)
      ok = ok && r.stops == 2 && r.resumed && r.stopped_seconds >= 5.0;
    if (!c.cars) ok = ok && r.max_lateral < 0.3;
    failures += !ok;
    std::printf("%s  %-30s progress %5.1f m, max lateral %.2f m, holds %d",
                ok ? "PASS" : "FAIL", c.name, r.progress, r.max_lateral, r.holds);
    if (c.cars)
      std::printf(", min circle gap %+.2f m (true geometry %+.2f m), offset beside cars %+.2f/%+.2f/%+.2f",
                  r.min_gap, r.min_gap_true, r.max_obst_lateral[0], r.max_obst_lateral[1], r.max_obst_lateral[2]);
    if (c.junctions)
      std::printf(", stops %d, last stop %.2f s at %+.2f m from junction entry",
                  r.stops, r.stopped_seconds, r.stop_past_entry);
    if (r.zero_divisions) std::printf(", ZeroDivisionError x%d", r.zero_divisions);
    std::printf("\n");
  }
  return failures ? 1 : 0;
}
