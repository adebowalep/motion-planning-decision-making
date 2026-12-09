/**********************************************
 * Self-Driving Car Nano-degree - Udacity
 *  Created on: September 20, 2020
 *      Author: Munir Jojo-Verge
 **********************************************/

/**
 * @file velocity_trajectory_generator.cpp
 **/

#include "velocity_profile_generator.h"

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <cstdlib>
#include <thread>

VelocityProfileGenerator::VelocityProfileGenerator() {}
VelocityProfileGenerator::~VelocityProfileGenerator() {}

void VelocityProfileGenerator::setup(const double& time_gap,
                                     const double& a_max,
                                     const double& slow_speed) {
  _time_gap = time_gap;
  _a_max = a_max;
  _slow_speed = slow_speed;
};

/*
This class computes a velocity trajectory from a starting speed to a desired
speed. It works in unison with the Behavioral plannner  as it needs to build a
velocity profile for each of the states that the vehicle can be in.
In the "Follow_lane" state we need to either speed up or speed down to maintain
a speed target. In the "decel_to_stop" state we need to create a profile that
allows us to decelerate smoothly to a stop line.

The order of precedence for handling these cases is stop sign handling and then
nominal lane maintenance. In a real velocity planner you would need to handle
the coupling between these states, but for simplicity this project can be
implemented by isolating each case.

For all trajectories, the required acceleration is given by _a_max (confortable
accel).
Look at the structs.h for details on the types of manuevers/states that the
behavior planner can be in.
*/

std::vector<TrajectoryPoint> VelocityProfileGenerator::generate_trajectory(
    const std::vector<PathPoint>& spiral, const double& desired_speed,
    const State& ego_state, const State& lead_car_state,
    const Maneuver& maneuver) const {
  // LOG(INFO) << "Lead car x: " << lead_car_state.location.x;

  std::vector<TrajectoryPoint> trajectory;
  double start_speed = utils::magnitude(ego_state.velocity);

  // LOG(INFO) << "Start Speed (m/s): " << start_speed;
  // LOG(INFO) << "Desired Speed (m/s): " << desired_speed;

  // Generate a trapezoidal trajectory to decelerate to stop.
  if (maneuver == DECEL_TO_STOP) {
    // LOG(INFO) << "Generating velocity trajectory for DECEL_TO_STOP";
    trajectory = decelerate_trajectory(spiral, start_speed);
  }
  // If we need to follow the lead vehicle, make sure we decelerate to its speed
  // by the time we reach the time gap point.
  else if (maneuver == FOLLOW_VEHICLE) {
    // LOG(INFO) << "Generating velocity trajectory for FOLLOW_VEHICLE";
    trajectory =
        follow_trajectory(spiral, start_speed, desired_speed, lead_car_state);
  }

  // Otherwise, compute the trajectory to reach our desired speed.
  else {
    // LOG(INFO) << "Generating velocity trajectory for NOMINAL TRAVEL";
    trajectory = nominal_trajectory(spiral, start_speed, desired_speed);
  }
  // Interpolate between the zeroth state and the first state.
  // This prevents the controller from getting stuck at the zeroth state.
  if (trajectory.size() > 1) {
    // Copy first so that heading, time, etc. are not left uninitialised.
    TrajectoryPoint interpolated_state = trajectory[0];
    interpolated_state.path_point.x =
        (trajectory[1].path_point.x - trajectory[0].path_point.x) * 0.1 +
        trajectory[0].path_point.x;
    interpolated_state.path_point.y =
        (trajectory[1].path_point.y - trajectory[0].path_point.y) * 0.1 +
        trajectory[0].path_point.y;
    interpolated_state.path_point.z =
        (trajectory[1].path_point.z - trajectory[0].path_point.z) * 0.1 +
        trajectory[0].path_point.z;
    interpolated_state.v =
        (trajectory[1].v - trajectory[0].v) * 0.1 + trajectory[0].v;
    trajectory[0] = interpolated_state;
  }

  return trajectory;
}

// Computes a velocity trajectory for deceleration to a full stop.
std::vector<TrajectoryPoint> VelocityProfileGenerator::decelerate_trajectory(
    const std::vector<PathPoint>& spiral, const double& start_speed) const {
  std::vector<TrajectoryPoint> trajectory;
  if (spiral.empty()) {
    return trajectory;
  }

  // Distance along the path to every point.
  std::vector<double> s(spiral.size(), 0.0);
  for (size_t i = 1; i < spiral.size(); ++i) {
    s[i] = s[i - 1] + utils::distance(spiral[i], spiral[i - 1]);
  }
  const double path_length = s.back();
  const double v0 = std::max(start_speed, 0.0);

  // Distance needed to stop from v0 at the comfortable deceleration.
  const double stop_distance = calc_distance(v0, 0.0, -_a_max);

  std::vector<double> speeds(spiral.size(), 0.0);
  if (stop_distance > path_length) {
    // Not enough room: brake harder, at the constant rate that reaches zero
    // exactly at the end of the path. A zero-length path stops immediately.
    if (path_length > DBL_EPSILON) {
      const double a_required = v0 * v0 / (2.0 * path_length);
      for (size_t i = 0; i < spiral.size(); ++i) {
        speeds[i] = calc_final_speed(v0, -a_required, s[i]);
      }
    }
  } else {
    // Trapezoidal profile: slow down to _slow_speed, hold it, then brake.
    const double cruise = std::min(v0, _slow_speed);
    for (size_t i = 0; i < spiral.size(); ++i) {
      const double slowing =
          std::max(calc_final_speed(v0, -_a_max, s[i]), cruise);
      // Fastest speed from which we can still stop at the end (integrating
      // backwards from v = 0, so the sign of "a" is positive).
      const double braking_limit =
          calc_final_speed(0.0, _a_max, path_length - s[i]);
      speeds[i] = std::min(slowing, braking_limit);
    }
  }
  speeds.back() = 0.0;

  double time{0.0};
  for (size_t i = 0; i < spiral.size(); ++i) {
    if (i > 0) {
      // Constant acceleration over a segment: dt = ds / average speed.
      const double speed_sum = speeds[i] + speeds[i - 1];
      if (speed_sum > DBL_EPSILON) {
        time += 2.0 * (s[i] - s[i - 1]) / speed_sum;
      }
    }
    TrajectoryPoint traj_point;
    traj_point.path_point = spiral[i];
    traj_point.v = speeds[i];
    traj_point.a = 0.0;
    traj_point.relative_time = time;
    trajectory.push_back(traj_point);
  }
  return trajectory;
}

// Computes a velocity trajectory for following a lead vehicle
std::vector<TrajectoryPoint> VelocityProfileGenerator::follow_trajectory(
    const std::vector<PathPoint>& spiral, const double& start_speed,
    const double& desired_speed, const State& lead_car_state) const {
  std::vector<TrajectoryPoint> trajectory;
  return trajectory;
}

// Computes a velocity trajectory for nominal speed tracking, a.k.a. Lane Follow
// or Cruise Control
std::vector<TrajectoryPoint> VelocityProfileGenerator::nominal_trajectory(
    const std::vector<PathPoint>& spiral, const double& start_speed,
    double const& desired_speed) const {
  std::vector<TrajectoryPoint> trajectory;
  if (spiral.empty()) {
    return trajectory;
  }
  double accel_distance;

  // LOG(INFO) << "MAX_ACCEL: " << _a_max;
  if (desired_speed < start_speed) {
    // LOG(INFO) << "decelerate";
    accel_distance = calc_distance(start_speed, desired_speed, -_a_max);
  } else {
    // LOG(INFO) << "accelerate";
    accel_distance = calc_distance(start_speed, desired_speed, _a_max);
  }

  size_t ramp_end_index{0};
  double distance{0.0};
  while (ramp_end_index < (spiral.size() - 1) && (distance < accel_distance)) {
    distance +=
        utils::distance(spiral[ramp_end_index], spiral[ramp_end_index + 1]);
    ramp_end_index += 1;
  }
  // LOG(INFO) << "ramp_end_index:" << ramp_end_index;

  double time_step{0.0};
  double time{0.0};
  double vi{start_speed};

  for (size_t i = 0; i < ramp_end_index; ++i) {
    auto dist = utils::distance(spiral[i], spiral[i + 1]);
    double vf;
    if (desired_speed < start_speed) {
      vf = calc_final_speed(vi, -_a_max, dist);

      if (vf < desired_speed) {
        vf = desired_speed;
      }
    } else {
      vf = calc_final_speed(vi, _a_max, dist);

      if (vf > desired_speed) {
        vf = desired_speed;
      }
    }
    TrajectoryPoint traj_point;
    traj_point.path_point = spiral[i];
    traj_point.v = vi;
    traj_point.relative_time = time;
    trajectory.push_back(traj_point);

    // LOG(INFO) << i << "- x: " << traj_point.path_point.x
    //          << ", y: " << traj_point.path_point.y
    //          << ", th: " << traj_point.path_point.theta
    //          << ", v: " << traj_point.v << ", t: " <<
    //          traj_point.relative_time;
    time_step = std::fabs(vf - vi) / _a_max;
    time += time_step;
    vi = vf;
  }

  for (size_t i = ramp_end_index; i < spiral.size() - 1; ++i) {
    TrajectoryPoint traj_point;
    traj_point.path_point = spiral[i];
    traj_point.v = desired_speed;
    traj_point.relative_time = time;
    trajectory.push_back(traj_point);

    auto dist = utils::distance(spiral[i], spiral[i + 1]);
    // This should never happen in a "nominal_trajectory", but it's a sanity
    // check
    if (std::abs(desired_speed) < DBL_EPSILON) {
      time_step = 0.0;
    } else {
      time_step = dist / desired_speed;
    }
    time += time_step;

    // LOG(INFO) << i << "- x: " << traj_point.path_point.x
    //          << ", y: " << traj_point.path_point.y
    //          << ", th: " << traj_point.path_point.theta
    //          << ", v: " << traj_point.v << ", t: " <<
    //          traj_point.relative_time;
  }
  // Add last point
  auto i = spiral.size() - 1;
  TrajectoryPoint traj_point;
  traj_point.path_point = spiral[i];
  // If the path ended before the speed ramp did, keep the speed actually
  // reachable instead of jumping to the target on the last point.
  traj_point.v = (ramp_end_index == i) ? vi : desired_speed;
  traj_point.relative_time = time;
  trajectory.push_back(traj_point);
  // LOG(INFO) << i << "- x: " << traj_point.path_point.x
  //          << ", y: " << traj_point.path_point.y
  //          << ", th: " << traj_point.path_point.theta
  //          << ", v: " << traj_point.v << ", t: " << traj_point.relative_time;

  // LOG(INFO) << "Trajectory Generated";
  return trajectory;
}

/*
Using d = (v_f^2 - v_i^2) / (2 * a), compute the distance
required for a given acceleration/deceleration.

Inputs: v_i - the initial speed in m/s.
        v_f - the final speed in m/s.
        a - the acceleration in m/s^2.
        */

double VelocityProfileGenerator::calc_distance(const double& v_i,
                                               const double& v_f,
                                               const double& a) const {
  double d{0.0};
  if (std::abs(a) < DBL_EPSILON) {
    d = std::numeric_limits<double>::infinity();
  } else {
    // TODO-calc distance: use one of the common rectilinear accelerated
    // equations of motion to calculate the distance traveled while going from
    // v_i (initial velocity) to v_f (final velocity) at a constant
    // acceleration/deceleration "a". HINT look at the description of this
    // function. Make sure you handle div by 0
    // v_f^2 = v_i^2 + 2 * a * d, solved for d. "a" is signed: negative when
    // braking.
    d = (v_f * v_f - v_i * v_i) / (2.0 * a);
  }
  return d;
}

/*
Using v_f = sqrt(v_i ^ 2 + 2ad), compute the final speed for a given
acceleration across a given distance, with initial speed v_i.
Make sure to check the discriminant of the radical. If it is negative,
return zero as the final speed.
Inputs : v_i - the initial speed in m / s.
v_f - the ginal speed in m / s.
a - the acceleration in m / s ^ 2.
*/
double VelocityProfileGenerator::calc_final_speed(const double& v_i,
                                                  const double& a,
                                                  const double& d) const {
  double v_f{0.0};
  // TODO-calc final speed: Calculate the final distance. HINT: look at the
  // description of this function. Make sure you handle negative discriminant
  // and make v_f = 0 in that case. If the discriminant is inf or nan return
  // infinity

  double disc = v_i * v_i + 2.0 * a * d;
  if (disc <= 0.0) {
    v_f = 0.0;
  } else if (disc == std::numeric_limits<double>::infinity() ||
             std::isnan(disc)) {
    v_f = std::numeric_limits<double>::infinity();
  } else {
    v_f = std::sqrt(disc);
  }
  //   std::cout << "v_i, a, d: " << v_i << ", " << a << ", " << d
  //             << ",  v_f: " << v_f << std::endl;
  return v_f;
}
