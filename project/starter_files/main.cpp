/**********************************************
 * Self-Driving Car Nano-degree - Udacity
 *  Created on: September 20, 2020
 *      Author: Munir Jojo-Verge
 				Aaron Brown
 **********************************************/

/**
 * @file main.cpp
 **/

#include <string>
#include <array>
#include <cfloat>
#include <chrono>
#include <cstdlib>
#include <fstream>
#include <cmath>
#include <iostream>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <tuple>
#include <vector>


#include "json.hpp"
#include <carla/client/ActorBlueprint.h>
#include <carla/client/BlueprintLibrary.h>
#include <carla/client/Client.h>
#include <carla/client/Map.h>
#include <carla/client/Sensor.h>
#include <carla/client/TimeoutException.h>
#include <carla/client/World.h>
#include <carla/geom/Transform.h>
#include <carla/image/ImageIO.h>
#include <carla/image/ImageView.h>
#include <carla/sensor/data/Image.h>
#include "Eigen/QR"
#include "behavior_planner_FSM.h"
#include "motion_planner.h"
#include "planning_params.h"
#include "utils.h"

#include <iostream>
#include <uWS/uWS.h>
#include <math.h>
#include <vector>

using namespace std;
using json = nlohmann::json;

#define _USE_MATH_DEFINES

string hasData(string s) {
  auto found_null = s.find("null");
    auto b1 = s.find_first_of("{");
    auto b2 = s.find_first_of("}");
    if (found_null != string::npos) {
      return "";
    } 
    else if (b1 != string::npos && b2 != string::npos) {
      return s.substr(b1, b2 - b1 + 1);
    }
    return "";
}


double angle_between_points(double x1, double y1, double x2, double y2){
  return atan2(y2-y1, x2-x1);
}

// Defined in behavior_planner_FSM.cpp (stop timer; kept out of the class).
void fsm_set_car_location(BehaviorPlannerFSM& fsm, double x, double y);
double fsm_seconds_in_stopped(BehaviorPlannerFSM& fsm);

BehaviorPlannerFSM behavior_planner(
      P_LOOKAHEAD_TIME, P_LOOKAHEAD_MIN, P_LOOKAHEAD_MAX, P_SPEED_LIMIT,
      P_STOP_THRESHOLD_SPEED, P_REQ_STOPPED_TIME, P_REACTION_TIME,
      P_MAX_ACCEL, P_STOP_LINE_BUFFER);

// Declare and initialize the Motion Planner and all its class requirements
MotionPlanner motion_planner(P_NUM_PATHS, P_GOAL_OFFSET, P_ERR_TOLERANCE);

bool have_obst = false;
vector<State> obstacles;

// ---------------------------------------------------------------------------
// Optional telemetry. Set PLANNER_TELEMETRY=/path/planner.jsonl to append one
// JSON object per planning cycle. Off by default; no effect on planning.
// t_wall is epoch seconds, so it can be joined with the client's client.jsonl.
// ---------------------------------------------------------------------------
double g_sim_time = 0.0;
string g_hold_reason = "none";
int g_goals = 0;
int g_spirals = 0;
double g_goal_dist = -1.0;
double g_goal_x = 0.0, g_goal_y = 0.0;

void write_telemetry(const json& rec){
  static ofstream out;
  static bool tried = false;
  if(!tried){
    tried = true;
    const char* path = std::getenv("PLANNER_TELEMETRY");
    if(path != nullptr && path[0] != '\0'){
      out.open(path, ios::app);
    }
  }
  if(out.is_open()){
    out << rec.dump() << '\n';
    out.flush();
  }
}

// Repeat the last point with zero speed, so the car waits at the end of the
// trajectory it already has.
void hold_position(vector<double>& x_points, vector<double>& y_points, vector<double>& v_points){
  const size_t max_points = 20;
  double point_x = x_points.back();
  double point_y = y_points.back();
  while( x_points.size() < max_points ){
    x_points.push_back(point_x);
    y_points.push_back(point_y);
    v_points.push_back(0);
  }
}

void path_planner_impl(vector<double>& x_points, vector<double>& y_points, vector<double>& v_points, double yaw, double velocity, State goal, bool is_junction, string tl_state, vector< vector<double> >& spirals_x, vector< vector<double> >& spirals_y, vector< vector<double> >& spirals_v, vector<int>& best_spirals){

  State ego_state;

  ego_state.location.x = x_points[x_points.size()-1];
  ego_state.location.y = y_points[y_points.size()-1];
  ego_state.velocity.x = velocity;
  // Planning starts at the END of the buffered path, so take the heading there:
  // from the last point to the nearest earlier point that is not on top of it.
  // The car's reported heading belongs to the start of the buffer and is only
  // used when the buffer gives no direction (one point, or all identical).
  ego_state.rotation.yaw = yaw;

  if( x_points.size() > 1 ){
  	ego_state.velocity.x = v_points[v_points.size()-1];
  	for(int i = static_cast<int>(x_points.size())-2; i >= 0; i--){
  		if(utils::distance(x_points[i], y_points[i], x_points.back(), y_points.back()) > 1e-3){
  			ego_state.rotation.yaw = angle_between_points(x_points[i], y_points[i], x_points.back(), y_points.back());
  			break;
  		}
  	}
  }

  Maneuver behavior = behavior_planner.get_active_maneuver();

  // The car itself is at the start of the buffer; the ego state above is its end.
  if( !x_points.empty() ){
    fsm_set_car_location(behavior_planner, x_points.front(), y_points.front());
  }

  goal = behavior_planner.state_transition(ego_state, goal, is_junction, tl_state);
  g_goal_x = goal.location.x;
  g_goal_y = goal.location.y;
  g_goal_dist = utils::distance(ego_state.location.x, ego_state.location.y, goal.location.x, goal.location.y);

  if(behavior == STOPPED){

  	g_hold_reason = "stopped";
  	hold_position(x_points, y_points, v_points);
  	return;
  }

  auto goal_set = motion_planner.generate_offset_goals(goal);
  g_goals = static_cast<int>(goal_set.size());

  auto spirals = motion_planner.generate_spirals(ego_state, goal_set);
  g_spirals = static_cast<int>(spirals.size());

  auto desired_speed = utils::magnitude(goal.velocity);

  State lead_car_state;  // = to the vehicle ahead...

  if(spirals.size() == 0){
  	cout << "Error: No spirals generated, holding position" << endl;
  	g_hold_reason = "no_spirals";
  	hold_position(x_points, y_points, v_points);
  	return;
  }

  for(int i = 0; i < spirals.size(); i++){

    auto trajectory = motion_planner._velocity_profile_generator.generate_trajectory( spirals[i], desired_speed, ego_state,
                                                                                    lead_car_state, behavior);

    vector<double> spiral_x;
    vector<double> spiral_y;
    vector<double> spiral_v;
    for(int j = 0; j < trajectory.size(); j++){
      double point_x = trajectory[j].path_point.x;
      double point_y = trajectory[j].path_point.y;
      double velocity = trajectory[j].v;
      spiral_x.push_back(point_x);
      spiral_y.push_back(point_y);
      spiral_v.push_back(velocity);  
    }

    spirals_x.push_back(spiral_x);
    spirals_y.push_back(spiral_y);
    spirals_v.push_back(spiral_v);

  }

  best_spirals = motion_planner.get_best_spiral_idx(spirals, obstacles, goal);
  // Empty means every candidate collides. Never drive one of them. The
  // visualiser reads best_spirals[-1], so send no spirals either.
  if(best_spirals.empty()){
  	cout << "All spirals collide, holding position" << endl;
  	g_hold_reason = "all_collide";
  	spirals_x.clear();
  	spirals_y.clear();
  	spirals_v.clear();
  	hold_position(x_points, y_points, v_points);
  	return;
  }
  int best_spiral_idx = best_spirals.back();

  int index = 0;
  int max_points = 20;
  int add_points = spirals_x[best_spiral_idx].size();
  while( x_points.size() < max_points && index < add_points ){
    double point_x = spirals_x[best_spiral_idx][index];
    double point_y = spirals_y[best_spiral_idx][index];
    double velocity = spirals_v[best_spiral_idx][index];
    index++;
    x_points.push_back(point_x);
    y_points.push_back(point_y);
    v_points.push_back(velocity);
  }


}


void path_planner(vector<double>& x_points, vector<double>& y_points, vector<double>& v_points, double yaw, double velocity, State goal, bool is_junction, string tl_state, vector< vector<double> >& spirals_x, vector< vector<double> >& spirals_y, vector< vector<double> >& spirals_v, vector<int>& best_spirals){

  g_hold_reason = "none";
  g_goals = 0;
  g_spirals = 0;
  g_goal_dist = -1.0;

  const int buffer_in = static_cast<int>(x_points.size());
  const Maneuver before = behavior_planner.get_active_maneuver();
  const double ego_x = x_points.empty() ? 0.0 : x_points.back();
  const double ego_y = y_points.empty() ? 0.0 : y_points.back();
  auto t0 = chrono::steady_clock::now();

  path_planner_impl(x_points, y_points, v_points, yaw, velocity, goal, is_junction, tl_state, spirals_x, spirals_y, spirals_v, best_spirals);

  double latency_ms = chrono::duration<double, milli>(chrono::steady_clock::now() - t0).count();

  double min_obst = -1.0;
  for(const auto& o : obstacles){
    double d = utils::distance(ego_x, ego_y, o.location.x, o.location.y);
    if(min_obst < 0.0 || d < min_obst) min_obst = d;
  }

  json rec;
  rec["t_wall"] = chrono::duration<double>(chrono::system_clock::now().time_since_epoch()).count();
  rec["t_sim"] = g_sim_time;
  rec["maneuver_before"] = static_cast<int>(before);
  rec["maneuver_after"] = static_cast<int>(behavior_planner.get_active_maneuver());
  rec["stopped_for_s"] = fsm_seconds_in_stopped(behavior_planner);
  rec["is_junction"] = is_junction;
  rec["tl_state"] = tl_state;
  rec["ego_x"] = ego_x;
  rec["ego_y"] = ego_y;
  rec["goal_x"] = g_goal_x;
  rec["goal_y"] = g_goal_y;
  rec["dist_to_goal"] = g_goal_dist;
  rec["candidates"] = g_goals;
  rec["spirals_generated"] = g_spirals;
  rec["spirals_colliding"] = best_spirals.empty() ? g_spirals : static_cast<int>(best_spirals.size()) - 1;
  rec["spirals_free"] = best_spirals.empty() ? 0 : g_spirals - (static_cast<int>(best_spirals.size()) - 1);
  rec["selected"] = best_spirals.empty() ? -1 : best_spirals.back();
  rec["hold"] = g_hold_reason;
  rec["latency_ms"] = latency_ms;
  rec["min_obstacle_center_dist"] = min_obst;
  rec["buffer_in"] = buffer_in;
  rec["buffer_out"] = static_cast<int>(x_points.size());
  write_telemetry(rec);
}

// yaw_points is optional (older clients do not send it). Missing or mismatched
// headings fall back to 0 rad, which is the original behaviour.
void set_obst(vector<double> x_points, vector<double> y_points, vector<double> yaw_points, vector<State>& obstacles, bool& obst_flag){

	for( int i = 0; i < x_points.size(); i++){
		State obstacle;
		obstacle.location.x = x_points[i];
		obstacle.location.y = y_points[i];
		if( yaw_points.size() == x_points.size() ){
			obstacle.rotation.yaw = yaw_points[i];
		}
		obstacles.push_back(obstacle);  
	}
	obst_flag = true;
}

int main ()
{
  cout << "starting server" << endl;
  uWS::Hub h;

  h.onMessage([](uWS::WebSocket<uWS::SERVER> ws, char *data, size_t length, uWS::OpCode opCode)
  {
    
        auto s = hasData(data);


        if (s != "") {
          auto data = json::parse(s);

          vector<double> x_points = data["traj_x"];
          vector<double> y_points = data["traj_y"];
          vector<double> v_points = data["traj_v"];
          double yaw = data["yaw"];
          double velocity = data["velocity"];
          double sim_time = data["time"];
          g_sim_time = sim_time;
          double waypoint_x = data["waypoint_x"];
          double waypoint_y = data["waypoint_y"];
          double waypoint_t = data["waypoint_t"];
          bool is_junction = data["waypoint_j"];
          string tl_state = data["tl_state"];

          if(!have_obst){
          	vector<double> x_obst = data["obst_x"];
          	vector<double> y_obst = data["obst_y"];
          	vector<double> yaw_obst;
          	if(data.find("obst_yaw") != data.end()){
          		yaw_obst = data["obst_yaw"].get< vector<double> >();
          	}
          	set_obst(x_obst, y_obst, yaw_obst, obstacles, have_obst);

          }

          State goal;
          goal.location.x = waypoint_x;
          goal.location.y = waypoint_y;
          goal.rotation.yaw = waypoint_t;

          vector< vector<double> > spirals_x;
          vector< vector<double> > spirals_y;
          vector< vector<double> > spirals_v;
          vector<int> best_spirals;

          path_planner(x_points, y_points, v_points, yaw, velocity, goal, is_junction, tl_state, spirals_x, spirals_y, spirals_v, best_spirals);

          json msgJson;
          msgJson["throttle"] = 0.25;
          msgJson["steer"] = 0.0;
          msgJson["trajectory_x"] = x_points;
          msgJson["trajectory_y"] = y_points;
          msgJson["trajectory_v"] = v_points;
          msgJson["spirals_x"] = spirals_x;
          msgJson["spirals_y"] = spirals_y;
          msgJson["spirals_v"] = spirals_v;
          msgJson["spiral_idx"] = best_spirals;
          msgJson["active_maneuver"] = behavior_planner.get_active_maneuver();

          //  min point threshold before doing the update
          // for high update rate use 19 for slow update rate use 4 
          msgJson["update_point_thresh"] = 16;

          auto msg = msgJson.dump();
  
      ws.send(msg.data(), msg.length(), uWS::OpCode::TEXT); 
      
    }

  });
  
  
  h.onConnection([](uWS::WebSocket<uWS::SERVER> ws, uWS::HttpRequest req) 
  {
      cout << "Connected!!!" << endl;
    });

  
    h.onDisconnection([&h](uWS::WebSocket<uWS::SERVER> ws, int code, char *message, size_t length) 
    {
      ws.close();
      cout << "Disconnected" << endl;
    });

    int port = 4567;
    if (h.listen("0.0.0.0", port))
    {
      cout << "Listening to port " << port << endl;
      h.run();
    } 
    else 
    {
      cerr << "Failed to listen to port" << endl;
      return -1;
    }
    

}
