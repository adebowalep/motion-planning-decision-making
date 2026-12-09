#pragma once
#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <vector>
#include "carla/geom/Transform.h"
namespace boost { template <typename T> using shared_ptr = std::shared_ptr<T>; }
namespace carla { namespace road { using JuncId = int32_t; }}
namespace carla { namespace client {
// A straight road along +x with one junction, enough to drive the goal code.
class Waypoint {
 public:
  double s = 0.0, junction_start = 1e9, junction_end = 1e9;
  carla::geom::Transform GetTransform() const { carla::geom::Transform t; t.location.x = s; return t; }
  std::vector<std::shared_ptr<Waypoint>> GetNext(double d) const {
    auto w = std::make_shared<Waypoint>(*this); w->s += d; return {w};
  }
  bool IsJunction() const { return s >= junction_start && s <= junction_end; }
  road::JuncId GetJunctionId() const { return IsJunction() ? 7 : -1; }
};
class Map {
 public:
  Waypoint road;
  std::shared_ptr<Waypoint> GetWaypoint(const carla::geom::Location& l) const {
    auto w = std::make_shared<Waypoint>(road); w->s = l.x; return w;
  }
};
}}
