/**********************************************
 * Self-Driving Car Nano-degree - Udacity
 *  Created on: September 20, 2020
 *      Author: Munir Jojo-Verge
 **********************************************/

/**
 * @file cost_functions.cpp
 **/

#include "cost_functions.h"

// Soft cost for collision-free paths that pass close to an obstacle. Kept small
// so that staying near the lane centre line remains the main preference.
constexpr double OBSTACLE_PROXIMITY_MARGIN = 1.0;  // m of circle-to-circle gap
constexpr double OBSTACLE_PROXIMITY_WEIGHT = 0.2;  // cost at zero gap

using namespace std;

namespace cost_functions {
// COST FUNCTIONS

double diff_cost(vector<double> coeff, double duration,
                 std::array<double, 3> goals, std::array<float, 3> sigma,
                 double cost_weight) {
  /*
  Penalizes trajectories whose coordinate(and derivatives)
  differ from the goal.
  */
  double cost = 0.0;
  vector<double> evals = evaluate_f_and_N_derivatives(coeff, duration, 2);
  //////////////cout << "26 - Evaluating f and N derivatives Done. Size:" <<
  /// evals.size() << endl;

  for (size_t i = 0; i < evals.size(); i++) {
    double diff = fabs(evals[i] - goals[i]);
    cost += logistic(diff / sigma[i]);
  }
  ////////////cout << "diff_coeff Cost Calculated " << endl;
  return cost_weight * cost;
}

double collision_circles_cost_spiral(const std::vector<PathPoint>& spiral,
                                     const std::vector<State>& obstacles) {
  // An empty path cannot be shown to be safe, so reject it.
  if (spiral.empty()) {
    return COLLISION;
  }

  bool collision{false};
  auto n_circles = CIRCLE_OFFSETS.size();
  // Smallest gap between any ego circle and any obstacle circle.
  double min_clearance = std::numeric_limits<double>::infinity();

  for (auto wp : spiral) {
    if (collision) {
      // LOG(INFO) << " ***** COLLISION DETECTED *********" << std::endl;
      break;
    }
    double cur_x = wp.x;
    double cur_y = wp.y;
    double cur_yaw = wp.theta;  // This is already in rad.

    for (size_t c = 0; c < n_circles && !collision; ++c) {
      // TODO-Circle placement: Where should the circles be at? The code below
      // is NOT complete. HINT: use CIRCLE_OFFSETS[c], sine and cosine to
      // calculate x and y: cur_y + CIRCLE_OFFSETS[c] * std::sin/cos(cur_yaw)
      // Circle c sits CIRCLE_OFFSETS[c] metres along the vehicle heading.
      double circle_center_x = cur_x + CIRCLE_OFFSETS[c] * std::cos(cur_yaw);
      double circle_center_y = cur_y + CIRCLE_OFFSETS[c] * std::sin(cur_yaw);

      for (auto obst : obstacles) {
        if (collision) {
          break;
        }
        auto actor_yaw = obst.rotation.yaw;
        for (size_t c2 = 0; c2 < n_circles && !collision; ++c2) {
          auto actor_center_x =
              obst.location.x + CIRCLE_OFFSETS[c2] * std::cos(actor_yaw);
          auto actor_center_y =
              obst.location.y + CIRCLE_OFFSETS[c2] * std::sin(actor_yaw);

          // TODO-Distance from circles to obstacles/actor: How do you calculate
          // the distance between the center of each circle and the
          // obstacle/actor
          double dist = std::hypot(circle_center_x - actor_center_x,
                                   circle_center_y - actor_center_y);

          collision = (dist < (CIRCLE_RADII[c] + CIRCLE_RADII[c2]));
          min_clearance = std::min(
              min_clearance, dist - (CIRCLE_RADII[c] + CIRCLE_RADII[c2]));
        }
      }
    }
  }
  if (collision) {
    return COLLISION;
  }
  // Collision free, but add a small cost when passing close to an obstacle.
  if (min_clearance < OBSTACLE_PROXIMITY_MARGIN) {
    return OBSTACLE_PROXIMITY_WEIGHT *
           (1.0 - min_clearance / OBSTACLE_PROXIMITY_MARGIN);
  }
  return 0.0;
}

double close_to_main_goal_cost_spiral(const std::vector<PathPoint>& spiral,
                                      State main_goal) {
  // The last point on the spiral should be used to check how close we are to
  // the Main (center) goal. That way, spirals that end closer to the lane
  // center-line, and that are collision free, will be prefered.
  auto n = spiral.size();
  if (n == 0) {
    return COLLISION;
  }

  // TODO-distance between last point on spiral and main goal: How do we
  // calculate the distance between the last point on the spiral (spiral[n-1])
  // and the main goal (main_goal.location). Use spiral[n - 1].x, spiral[n -
  // 1].y and spiral[n - 1].z.
  // Use main_goal.location.x, main_goal.location.y and main_goal.location.z
  // Ex: main_goal.location.x - spiral[n - 1].x
  double delta_x = main_goal.location.x - spiral[n - 1].x;
  double delta_y = main_goal.location.y - spiral[n - 1].y;
  double delta_z = main_goal.location.z - spiral[n - 1].z;

  auto dist = std::sqrt((delta_x * delta_x) + (delta_y * delta_y) +
                        (delta_z * delta_z));

  auto cost = logistic(dist);
  // LOG(INFO) << "distance to main goal: " << dist;
  // LOG(INFO) << "cost (log): " << cost;
  return cost;
}
}  // namespace cost_functions
