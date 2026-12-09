// TEST STUB ONLY - minimal stand-in for CARLA headers, never used on the VM.
#pragma once
namespace carla { namespace geom {
struct Vector3D {
  float x = 0.0f, y = 0.0f, z = 0.0f;
  Vector3D() = default;
  Vector3D(float ix, float iy, float iz) : x(ix), y(iy), z(iz) {}
};
}}
