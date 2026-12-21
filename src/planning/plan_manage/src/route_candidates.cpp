#include <plan_manage/route_candidates.h>
#include <algorithm>
#include <limits>

namespace tgh {
namespace {
using Path = std::vector<Vec>;

bool valid(const Grid& g, Vec p) {
  return p.allFinite() && (p.array() >= g.origin.array()).all() &&
         p.x() < g.origin.x() + g.nx * g.resolution &&
         p.y() < g.origin.y() + g.ny * g.resolution;
}

// Traverse each crossed cell, including both neighbours at exact corner hits.
// Unknown tails are allowed for global guidance only. Execution uses a separate
// observed-space, vehicle-size and time-dependent check.
bool clear(const Grid& g, Vec a, Vec b, bool observed = false) {
  auto traversable = [&](int x, int y) {
    const int state = g.at(x, y);
    return state == 0 || (!observed && state == -1);
  };
  if (!valid(g, a) || !valid(g, b)) return false;
  a = (a - g.origin) / g.resolution;
  b = (b - g.origin) / g.resolution;
  const Vec d = b - a;
  Eigen::Vector2i cell = a.array().floor().cast<int>();
  const Eigen::Vector2i last = b.array().floor().cast<int>();
  while (traversable(cell.x(), cell.y())) {
    if (cell == last) return true;
    Vec t;
    for (int i = 0; i < 2; ++i)
      t[i] = cell[i] == last[i] ? std::numeric_limits<double>::infinity()
                                : (cell[i] + int(d[i] > 0) - a[i]) / d[i];
    if (std::abs(t.x() - t.y()) < 1e-12) {
      if (!traversable(cell.x() + (d.x() > 0 ? 1 : -1), cell.y()) ||
          !traversable(cell.x(), cell.y() + (d.y() > 0 ? 1 : -1))) return false;
    }
    if (t.x() <= t.y()) cell.x() += d.x() > 0 ? 1 : -1;
    if (t.y() <= t.x()) cell.y() += d.y() > 0 ? 1 : -1;
  }
  return false;
}

// Compare ordered intersections on cell-centre scan lines. A nonzero winding
// around an observed obstacle distinguishes two branches. A shared prefix or a
// change in sampling density alone does not.
bool sameBranch(const Grid& g, const Path& a, const Path& b) {
  double lo = a.front().y(), hi = lo;
  for (const auto* path : {&a, &b}) {
    for (const Vec& p : *path) {
      lo = std::min(lo, p.y());
      hi = std::max(hi, p.y());
    }
  }
  std::vector<std::pair<double, int>> cuts;
  for (int y = int((lo-g.origin.y())/g.resolution); y <= int((hi-g.origin.y())/g.resolution); ++y) {
    cuts.clear();
    const double row = g.center(0, y).y();
    for (const auto* path : {&a, &b}) {
      for (size_t k = 1; k < path->size(); ++k) {
        const Vec &p = (*path)[k-1], &q = (*path)[k];
        if ((p.y() <= row) == (q.y() <= row)) continue;
        const double x = p.x() + (q.x()-p.x()) * (row-p.y()) / (q.y()-p.y());
        cuts.emplace_back(x, (path == &a ? 1 : -1) * (p.y() < q.y() ? 1 : -1));
      }
    }
    std::sort(cuts.begin(), cuts.end());
    int winding = 0;
    for (size_t k = 1; k < cuts.size(); ++k) {
      winding += cuts[k-1].second;
      if (!winding) continue;
      const int first = std::ceil((cuts[k-1].first-g.origin.x())/g.resolution-.5);
      for (int x = first; g.center(x,y).x() < cuts[k].first; ++x)
        if (g.at(x, y) == 1) return false;
    }
  }
  return true;
}

Path currentSuffix(const Grid& g, const Route* previous, Vec start, Vec goal, Vec target) {
  if (!previous || previous->path.size() < 2) return {};
  if (previous->user_goal.value_or(previous->path.back()) != target) return {};
  const bool resize = previous->path.back() != goal;
  const auto& path = previous->path;
  double best = std::numeric_limits<double>::infinity();
  size_t next = 0;
  for (size_t k = 1; k < path.size(); ++k) {
    if (!valid(g, path[k-1])) return {};
    const Vec d = path[k] - path[k-1];
    if (d.squaredNorm() < 1e-12) continue;
    const Vec p = path[k-1] + d * std::clamp((start-path[k-1]).dot(d)/d.squaredNorm(), 0., 1.);
    const double distance = (start-p).norm();
    if (distance < best) {best = distance; next = k;}
  }
  if (best > 3*g.resolution) return {};
  Path out{start};
  if (resize) {
    // Observation points move on the ray to the navigation goal. Clip the
    // old approach at the nearer endpoint before checking visibility. A new
    // obstacle behind that point must not invalidate the common prefix.
    const Vec axis = target-start;
    if (!axis.allFinite() || axis.norm() < 1e-8) return {};
    const Vec dir = axis.normalized(), old = path.back()-start;
    const Vec side(-dir.y(),dir.x());
    if (old.dot(dir) <= 0 || (goal-start).dot(dir) <= 0 ||
        std::abs(old.dot(side)) > g.resolution ||
        std::abs((goal-start).dot(side)) > g.resolution) return {};
    const Vec end = (path.back()-goal).dot(dir) > 0 ? goal : path.back();
    for (size_t k = next; k < path.size(); ++k) {
      const Vec from = out.back();
      const double remaining = (end-from).dot(dir);
      const double step = (path[k]-from).dot(dir);
      if (!(remaining > 0)) return {};
      if (step >= remaining) {
        const Vec cut = from + (remaining/step)*(path[k]-from);
        if ((cut-end).norm() > 3*g.resolution || !clear(g,from,cut,true) ||
            !clear(g,cut,end,true)) return {};
        out.push_back(cut);
        if (cut != end) out.push_back(end);
        break;
      }
      if (!clear(g,from,path[k],true)) return {};
      out.push_back(path[k]);
    }
    // Never use a shared approach to select a side of a newly seen divider.
    if (out.back() != end || !clear(g,start,end,true) || !clear(g,start,goal) ||
        !sameBranch(g,out,Path{start,end})) return {};
    return {start,goal};  // Identity only. Raw EGVG paths are still mandatory.
  }
  for (size_t k = next; k < path.size(); ++k) {
    if (!clear(g, out.back(), path[k])) return {};
    if ((out.back()-path[k]).norm() > 1e-8) out.push_back(path[k]);
  }
  return out;
}

Vec positionAt(const Path& path, double s) {
  for (size_t k = 1; k < path.size(); ++k) {
    const Vec step = path[k] - path[k-1];
    if (s < step.norm()) return path[k-1] + step.normalized()*s;
    s -= step.norm();
  }
  return path.back();
}
}  // namespace

std::vector<Route> routes(const Scene& scene, Vec start, double yaw, Vec goal,
                          const std::vector<std::vector<Eigen::Vector3d>>& raw,
                          const Route* previous, int limit,
                          std::optional<Vec> user_goal) {
  const auto& g = scene.grid;
  if (raw.empty() || limit <= 0 || !std::isfinite(yaw) || g.nx <= 0 || g.ny <= 0 ||
      !(g.resolution > 0) || !std::isfinite(g.resolution) || !valid(g,start) || !valid(g,goal) ||
      g.cells.size() != size_t(g.nx)*g.ny || (goal-start).norm() < 1e-8) return {};
  const auto last = currentSuffix(g, previous, start, goal, user_goal.value_or(goal));
  struct Candidate {Route route; double cost;};
  std::vector<Candidate> candidates;
  for (const auto& input : raw) {
    // EGVG quantizes endpoint coordinates, but may also return a distant graph
    // endpoint when its connector failed. Only correct cell-scale roundoff.
    if (input.size() < 2 || !input.front().allFinite() || !input.back().allFinite() ||
        (input.front().head<2>()-start).norm() > 1.42*g.resolution ||
        (input.back().head<2>()-goal).norm() > 1.42*g.resolution) continue;
    Route r{0, {start}, 0., user_goal};
    bool ok = true;
    for (size_t k = 1; k < input.size(); ++k) {
      const Vec p = k+1 == input.size() ? goal : Vec(input[k].head<2>());
      if (!input[k].allFinite() || !clear(g, r.path.back(), p)) {ok = false; break;}
      const double distance = (p-r.path.back()).norm();
      if (distance < 1e-8) continue;
      r.length += distance;
      r.path.push_back(p);
    }
    if (!ok || r.path.size() < 2) continue;
    const Vec dir = (r.path[1]-start).normalized();
    double cost = r.length + .1 * std::min(r.length,10./g.resolution) *
                  (1-dir.dot(Vec(std::cos(yaw), std::sin(yaw))));
    if (!last.empty() && previous->path.back() == goal) {
      double deviation = 0;
      int n = 0;
      for (double s = 0; s < std::min(10.,r.length); s += g.resolution) {
        deviation += (positionAt(last, s) - positionAt(r.path, s)).norm();
        ++n;
      }
      cost += .5 * deviation/n;
    }
    if (!last.empty() && sameBranch(g, r.path, last)) r.branch = previous->branch;
    candidates.push_back({std::move(r), cost});
  }
  std::sort(candidates.begin(), candidates.end(), [](const Candidate& a, const Candidate& b) {
    if (a.cost != b.cost) return a.cost < b.cost;
    const auto& x = a.route.path;
    const auto& y = b.route.path;
    return std::lexicographical_compare(x.begin(), x.end(), y.begin(), y.end(),
        [](const Vec& p, const Vec& q){return p.x() == q.x() ? p.y() < q.y() : p.x() < q.x();});
  });
  std::vector<Route> selected;
  int id = 1;
  for (auto& item : candidates) {
    Route& r = item.route;
    if (std::any_of(selected.begin(), selected.end(), [&](const Route& other) {
          return sameBranch(g, r.path, other.path);
        })) continue;
    const bool active = r.branch > 0;
    if (!active) {
      if (previous && id == previous->branch) ++id;
      r.branch = id++;
    }
    if (int(selected.size()) < limit) selected.push_back(std::move(r));
    else if (active && limit > 1) selected.back() = std::move(r);
  }
  return selected;
}

void guideTurn(const Scene& scene, Route& route, double yaw, double min_radius,
               double clearance, int previous_side) {
  const auto& g=scene.grid;
  if(route.user_goal || route.path.size()!=2 || !std::isfinite(yaw) ||
     !(min_radius>0 && clearance>0) ||
     !(g.resolution>0) || g.cells.size()!=size_t(g.nx)*g.ny)return;
  const Vec a=route.path.front(), goal=route.path.back(), d=goal-a;
  const Vec axis(std::cos(yaw),std::sin(yaw)), left(-axis.y(),axis.x());
  // Leave some steering authority to correct tracking errors. Do not
  // initiate a full loop in response to a small terminal overshoot.
  const double radius=1.5*min_radius;
  if(d.dot(axis)>=0 || d.norm()<2*radius)return;
  const int first=previous_side ? previous_side : (d.dot(left)>=0 ? 1 : -1);
  for(int sign : {first,-first}) {
    const Vec side=sign*left, center=a+radius*side, q=goal-center;
    if(q.norm()<=radius)continue;
    // Tangent from the initial turning circle to the requested goal.
    double angle=std::atan2(q.dot(side),q.dot(axis))+std::asin(radius/q.norm());
    if(angle<0)angle+=2*M_PI;
    if(angle>1.5*M_PI)continue;
    const int n=std::max(2,int(std::ceil(angle*radius/g.resolution)));
    // Include half a sample interval and the cell half diagonal.
    const double margin=clearance+(.5+std::sqrt(.5))*g.resolution;
    const int span=std::ceil(margin/g.resolution);
    Path path{a};
    bool free=true;
    for(int k=0;k<=n && free;++k) {
      const double t=angle*k/n;
      const Vec p=center+radius*(std::sin(t)*axis-std::cos(t)*side);
      const Eigen::Vector2i cell=((p-g.origin)/g.resolution).array().floor().cast<int>();
      for(int y=cell.y()-span;y<=cell.y()+span && free;++y)
        for(int x=cell.x()-span;x<=cell.x()+span;++x)
          if(g.at(x,y)!=0 && (g.center(x,y)-p).squaredNorm()<=margin*margin) {
            free=false;
            break;
          }
      if(k>0)path.push_back(p);
    }
    if(!free || !clear(g,path.back(),goal))continue;
    path.push_back(goal);
    if(!sameBranch(g,path,route.path))continue;
    route.length=angle*radius+(goal-path[n]).norm();
    route.path=std::move(path);
    route.turn=sign;
    return;
  }
}

std::optional<Vec> observationGoal(const Scene& scene,Vec start,Vec goal,double reserve) {
  const auto& g=scene.grid;
  if(!(g.resolution>0 && reserve>0) || !valid(g,start) || !valid(g,goal) ||
     g.cells.size()!=size_t(g.nx)*g.ny)return {};
  const double length=(goal-start).norm(),step=.5*g.resolution;
  if(length<reserve+2*step)return {};
  const Vec direction=(goal-start)/length;
  for(double d=0;d<length;d+=step) {
    const Vec at=(start+d*direction-g.origin)/g.resolution;
    if(g.at(int(at.x()),int(at.y()))==0)continue;
    // Use the near face of the previous sampling interval. Repeated
    // requests must not creep through the reserved stopping distance.
    const double approach=d-step-reserve;
    if(approach<g.resolution)return {};
    return start+approach*direction;
  }
  return {};
}

std::vector<Vec> alternateGates(const Scene& scene, Vec start, Vec goal) {
  const auto& g = scene.grid;
  const Vec d = goal - start;
  if (g.nx <= 0 || g.ny <= 0 || !(g.resolution > 0) || !std::isfinite(g.resolution) ||
      g.cells.size() != size_t(g.nx)*g.ny || !valid(g, start) || !valid(g, goal) ||
      d.norm() < 2*g.resolution) return {};
  const Vec normal = Vec(-d.y(),d.x()).normalized();
  std::vector<Vec> gates;
  for (const double sign : {1., -1.}) {
    // Prefer the central opening. Once the vehicle approaches a divider,
    // that section can move past its visible face. Bounded neighbouring
    // cross sections still require a real hit and an observed free band.
    const size_t before = gates.size();
    for (double fraction : {.5, 1./3, 2./3, .25, .75}) {
      const Vec center = start + fraction*d;
      bool separated = false;
      double begin = -1;
      for (int k = 0; k <= 2*(g.nx+g.ny); ++k) {
        const double s = .5*k*g.resolution;
        const Vec p = center + sign*s*normal;
        const bool inside = valid(g,p);
        const int occupancy = !inside ? -1 :
            g.at(int((p.x()-g.origin.x())/g.resolution), int((p.y()-g.origin.y())/g.resolution));
        if (occupancy == 0 && separated) {
          if (begin < 0) begin = s;
        } else {
          if (begin >= 0 && s - begin >= 2*g.resolution) {
            gates.push_back(center + sign*.5*(begin+s)*normal);
            break;
          }
          begin = -1;
          if (!inside) break;
          if (occupancy == 1) separated = true;
        }
      }
      if (gates.size() > before) break;
    }
  }
  return gates;
}
}  // namespace tgh
