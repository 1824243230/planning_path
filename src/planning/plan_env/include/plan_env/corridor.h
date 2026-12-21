#pragma once
#include "plan_env/dynamic_scene.h"

namespace tgh {
struct Vehicle {
  double wheel_base=.5, steering=M_PI/4, max_vel=2, max_acc=1.5, steering_rate=2.5;
  double radius() const { return wheel_base/std::tan(steering); }
};
struct Plane { Vec n; double b; };
struct Cell { std::vector<Plane> planes; };
}  // namespace tgh
