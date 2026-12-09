#pragma once
#include "carla/geom/Vector3D.h"
namespace carla { namespace geom {
struct Location : Vector3D {
  using Vector3D::Vector3D;
  Location() = default;
  Location operator-(const Location& o) const { return Location(x - o.x, y - o.y, z - o.z); }
};
}}
