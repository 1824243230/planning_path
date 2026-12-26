// Standalone C3/P3 benchmark. Only the call to plan() is timed.
#include <plan_manage/research_planner.h>

#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <random>
#include <string_view>

namespace {
using namespace tgh;
using Clock = std::chrono::steady_clock;

Job makeJob(std::string_view scene, int seed) {
  std::mt19937 engine(seed);
  std::uniform_real_distribution<double> uniform(0., 1.);
  const auto draw = [&] { return uniform(engine); };

  Job job;
  job.epoch = 2;
  job.start = {{0., 0.}, 0., 0., 0., 10.12};
  auto& bounds = job.config.bounds;
  bounds.timing = .01;
  bounds.hidden_min_radius = .35;

  auto snapshot = std::make_shared<Scene>();
  snapshot->version = 5;
  snapshot->stamp = 10.;
  auto& grid = snapshot->grid;
  grid.resolution = .1;
  grid.nx = scene == "straight" ? 300 : 200;
  grid.ny = scene == "straight" ? 300 : 160;
  grid.origin = scene == "straight" ? Vec(-36., -15.) : Vec(-6., -8.);
  grid.cells.assign(grid.nx * grid.ny, 0);

  if (scene == "straight") {
    // Moving handover with enough road to brake to the goal.
    const double yaw = M_PI * (draw() - .5);
    const double speed = .1 + 1.9 * draw();
    const double length = .15 + speed * speed / 2.4 + 2. * draw();
    job.start = {{-21.25, 0.}, yaw, speed, 0., 10.12};
    const Vec goal = job.start.p + length * Vec(std::cos(yaw), std::sin(yaw));
    job.routes = {{1, {job.start.p, goal}, length}};
  } else if (scene == "crossing") {
    // Narrow prediction bounds expose distinct departure windows.
    bounds.ev = bounds.ep = bounds.accel = .005;
    const double length = .35 + draw();
    job.routes = {{1, {{0., 0.}, {length, 0.}}, length}};
    const double x = length * .6 + .2 + .8 * draw();
    const double y = -.95 - 2.3 * draw();
    snapshot->tracks.push_back({8, 10., {x, y}, {0., 1.}, .35, .04, true, true, 8});
    if (seed % 2)
      snapshot->tracks.push_back({9, 10., {.45, -1.7}, {0., 1.}, .35, .04, true, true, 8});
  } else {
    // Mix direct and bent guides, visibility limits and tracked objects.
    const int kind = seed % 7;
    const double x = .2 + 7.8 * draw();
    if (kind < 2) {
      const double y = kind == 0 ? 0. : x * (draw() - .5);
      job.routes = {{1, {{0., 0.}, {x, y}}, std::hypot(x, y)}};
    } else {
      const double y = 4. * (draw() - .5);
      job.routes = {{1, {{0., 0.}, {x / 2, y}, {x, 0.}}, 2 * std::hypot(x / 2, y)}};
    }
    if (seed % 3) {
      const double side = 1. + 5. * draw();
      const double ahead = 1. + 9. * draw();
      // The car is in cell (60, 80). Outside this rectangle is unknown.
      for (int row = 0; row < grid.ny; ++row)
        for (int col = 0; col < grid.nx; ++col)
          if (std::abs(row - 80) > 10 * side || col - 60 > 10 * ahead || 60 - col > 10 * side)
            grid.cells[row * grid.nx + col] = -1;
    }
    if (kind == 3 || kind == 4) {
      const bool moving = kind == 4;
      snapshot->tracks.push_back({8, 10., {1.5, 1.5}, {0., moving ? -.3 : 0.},
                                  .46, .04, moving, moving, 8});
    }
    if (kind == 5) job.start.speed = .3;
  }
  job.scene = snapshot;
  return job;
}

void run(std::string_view scene, int count) {
  for (int seed = 0; seed < count; ++seed) {
    auto job = makeJob(scene, seed);
    // Give the worker headroom to compare algorithms independently of ROS scheduling.
    const auto begin = Clock::now();
    job.deadline = begin + std::chrono::milliseconds(500);
    const auto result = plan(job);
    const double ms = std::chrono::duration<double, std::milli>(Clock::now() - begin).count();

    const auto* winner = result.winner < 0 ? nullptr : &result.candidates.at(result.winner);
    const bool waiting = winner && job.start.speed == 0 && winner->profile.at(1).speed < 1e-8;
    std::cout << scene << ',' << seed << ',' << ms << ',' << result.winner << ',' << waiting
              << ',' << result.attempted << ',' << result.postcheck;
    if (winner) {
      const auto& end = winner->profile.back();
      const Vec& goal = job.routes.front().path.back();
      std::cout << ',' << winner->rank.cost << ',' << winner->rank.margin
                << ',' << end.p.x() << ',' << end.p.y() << ',' << end.time
                << ',' << (end.p - goal).norm() << ',' << (winner->seed_profile.back().p - goal).norm();
    } else {
      std::cout << ",,,,,,,";
    }
    std::cout << ',' << std::quoted(result.reason) << ',' << result.timeout << '\n';
  }
}
}  // namespace

int main() {
  std::cout << std::setprecision(std::numeric_limits<double>::max_digits10)
            << "scene,seed,plan_ms,winner,waiting,attempted,postcheck,cost,margin_s,"
               "end_x,end_y,end_time_s,goal_error_m,seed_error_m,reason,timeout\n";
  run("mixed", 1200);
  run("crossing", 250);
  run("straight", 1000);
  return std::cout ? 0 : 1;
}
