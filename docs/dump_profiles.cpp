// Prints "profile,distance,speed" rows for the plotted test inputs.
#include <cstdio>
#include "planning_params.h"
#include "velocity_profile_generator.h"

static std::vector<PathPoint> straight(double length, int n) {
  std::vector<PathPoint> p(n, PathPoint());
  for (int i = 0; i < n; ++i) p[i].x = length * i / (n - 1);
  return p;
}
static void print(const char* name, const std::vector<TrajectoryPoint>& t) {
  for (const auto& q : t) std::printf("%s,%f,%f\n", name, q.path_point.x, q.v);
}
int main() {
  VelocityProfileGenerator g;
  g.setup(P_TIME_GAP, P_MAX_ACCEL, P_SLOW_SPEED);
  const auto path = straight(8.0, P_NUM_POINTS_IN_SPIRAL);
  print("nominal", g.nominal_trajectory(path, 0.0, P_SPEED_LIMIT));
  print("decel", g.decelerate_trajectory(path, P_SPEED_LIMIT));
}
