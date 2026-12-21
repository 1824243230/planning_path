#include "plan_env/obstacle_tracker.h"
#include <algorithm>
#include <map>
#include <tuple>

namespace tgh {
namespace {
constexpr double kRangeSigma=.008;  // VLP-16 range noise in the simulator.
using Key = std::pair<int,int>;
Key cell(const Vec& p, double resolution) {
  return {int(std::floor(p.x()/resolution)), int(std::floor(p.y()/resolution))};
}

// A moving viewpoint changes the exposed arc without moving the cylinder.
// Use the simulation's fixed radius and only this scan's surface returns.
// Competing straight surfaces retain their original wall/edge evidence.
bool cylinderCenter(const std::vector<Vec>& hits, Vec sensor, double radius, double voxel, Vec& center) {
  if(hits.size()<6 || !(radius>0.))return false;
  Vec mean=Vec::Zero();
  for(const Vec& p:hits)mean+=p;
  mean/=hits.size();
  Eigen::Matrix2d scatter=Eigen::Matrix2d::Zero();
  for(const Vec& p:hits) {
    const Vec d=p-mean;
    scatter+=d*d.transpose();
  }
  const double angle=.5*std::atan2(2*scatter(0,1),scatter(0,0)-scatter(1,1));
  Vec normal(-std::sin(angle),std::cos(angle));
  if(normal.dot(mean-sensor)<0)normal=-normal;
  center=mean+radius*normal;

  // Huber loss bounds the influence of a stray range return. Reject a
  // poorly conditioned arc rather than invent a centre along its tangent.
  for(int round=0;round<7;++round) {
    double xx=0,xy=0,yy=0;
    Vec rhs=Vec::Zero();
    for(const Vec& p:hits) {
      Vec n=center-p;
      const double length=n.norm();
      if(length<1e-8)return false;
      n/=length;
      const double err=length-radius;
      const double w=1./std::max(1.,std::abs(err)/(1.5*kRangeSigma));
      xx+=w*n.x()*n.x();xy+=w*n.x()*n.y();yy+=w*n.y()*n.y();
      rhs-=w*err*n;
    }
    const double det=xx*yy-xy*xy;
    if(det<.01*(xx+yy)*(xx+yy))return false;
    const Vec step=(Vec(yy*rhs.x()-xy*rhs.y(),xx*rhs.y()-xy*rhs.x()))/det;
    center+=step;
    if(step.norm()<1e-6)break;
  }
  // The disturbance trials add lateral range scatter. Estimate it from
  // this scan without consulting the trial configuration or prior state.
  double sigma=kRangeSigma;
  if(hits.size()>=30) {
    std::vector<double> errors;
    for(const Vec& p:hits)errors.push_back(std::abs((center-p).norm()-radius));
    auto median=errors.begin()+errors.size()/2;
    std::nth_element(errors.begin(),median,errors.end());
    sigma=std::max(kRangeSigma,std::min(voxel,1.4826*(*median)));
  }
  double radial=0;
  Vec sum=Vec::Zero();
  scatter.setZero();
  size_t support=0;
  for(const Vec& p:hits) {
    const Vec ray=p-sensor;
    const double err=(center-p).norm()-radius;
    // The lidar sees the near side of an opaque cylinder.
    if(std::abs(err)>3*sigma || (center-p).dot(ray)<-3*sigma*ray.norm())continue;
    ++support;
    radial+=err*err;
    const Vec d=p-mean;
    sum+=d;
    scatter+=d*d.transpose();
  }
  if(support*10<hits.size()*9)return false;
  // Compare with the best line on the SAME inliers. A few samples on a
  // second face of a wall must not make the dominant face look curved.
  scatter-=sum*sum.transpose()/support;
  const double planar=.5*(scatter.trace()-std::hypot(scatter(0,0)-scatter(1,1),2*scatter(0,1)));
  // A larger sample can resolve a smaller improvement under range noise.
  const double ratio=sigma>2*kRangeSigma ? std::max(.6,1.-3./std::sqrt(support)) : .6;
  return radial<ratio*planar;
}
}

// The voxel representatives and traversal order are deterministic across replays.
std::vector<Detection> Tracker::cluster(const std::vector<Eigen::Vector3d>& world, Vec sensor) const {
  std::map<Key,std::vector<Vec>> voxels;
  for (const auto& p:world) {
    if (!p.allFinite() || p.z() < cfg_.height_min || p.z() > cfg_.height_max ||
        (p.head<2>()-sensor).norm()<.3) continue;
    voxels[cell(p.head<2>(),cfg_.voxel)].push_back(p.head<2>());
  }
  std::vector<Vec> points;
  std::vector<const std::vector<Vec>*> returns;
  std::map<Key,std::vector<size_t>> bins;
  for (const auto& kv:voxels) {
    bins[cell(kv.second.front(),cfg_.link)].push_back(points.size());
    points.push_back(kv.second.front());
    returns.push_back(&kv.second);
  }
  std::vector<bool> used(points.size());
  std::vector<Detection> out;
  std::vector<size_t> retry;
  auto visit=[&](size_t i,bool dense_only) {
    if(used[i])return;
    used[i]=true;
    std::vector<size_t> q{i};
    Vec lo=points[i], hi=lo;
    for (size_t j=0;j<q.size();++j) {
      Vec p=points[q[j]];
      lo=lo.cwiseMin(p); hi=hi.cwiseMax(p);
      auto k=cell(p,cfg_.link);
      for(int y=k.second-1;y<=k.second+1;++y)
        for(int x=k.first-1;x<=k.first+1;++x) {
          auto it=bins.find({x,y});
          if(it==bins.end()) continue;
          for(auto a:it->second)
            if (!used[a] && (points[a]-p).norm()<=cfg_.link) {
              q.push_back(a);
              used[a]=true;
            }
        }
    }
    double r=(hi-lo).norm()*.5;
    if(r>cfg_.max_radius) {
      // A few scattered returns can connect a cylinder to an entire wall.
      // Within oversized components retry connected dense voxels only.
      if(!dense_only)
        for(size_t index:q)if(returns[index]->size()>=3)retry.push_back(index);
      return;
    }
    if(q.size()<3)return;
    std::vector<Vec> hits;
    for(size_t index:q)
      hits.insert(hits.end(),returns[index]->begin(),returns[index]->end());
    Vec center;
    const double bound=std::max(cfg_.min_radius,r+cfg_.voxel);
    if(cylinderCenter(hits,sensor,cfg_.min_radius,cfg_.voxel,center)) {
      out.push_back({center,bound,Vec::Zero(),Vec::Constant(cfg_.min_radius)});
      return;
    }
    // A dense subset of an oversized surface needs positive shape evidence.
    if(dense_only)return;
    // A moving occlusion edge changes a wall fragment's centroid without
    // moving its surface. Keep these returns as static ray hits. Preserve
    // small, sparse first detections in the association pool.
    Vec tangent=Vec::Zero();
    if(r>.01) {
      Vec centroid=Vec::Zero();
      for(auto index:q)centroid+=points[index];
      centroid/=q.size();
      Eigen::Matrix2d scatter=Eigen::Matrix2d::Zero();
      for(auto index:q) {
        Vec d=points[index]-centroid;
        scatter+=d*d.transpose();
      }
      double det=scatter(0,0)*scatter(1,1)-scatter(0,1)*scatter(1,0);
      if(det<.008*std::pow(scatter.trace(),2)) {
        const double theta=.5*std::atan2(2*scatter(0,1),scatter(0,0)-scatter(1,1));
        Vec axis(std::cos(theta),std::sin(theta));
        // Even at grazing incidence a wall spans multiple rays. Test
        // its transverse width, not the angle of the surface alone.
        // A depth stack on one ray must retain radial motion evidence.
        const Vec ray=(centroid-sensor).normalized();
        const double width=2*r*std::abs(axis.x()*ray.y()-axis.y()*ray.x());
        // Half a horizontal VLP-16 beam spacing resolves two distinct
        // directions even if the projected fragment is less than a voxel.
        if(width>=(centroid-sensor).norm()*M_PI/1875.)tangent=axis;
      }
    }
    out.push_back({(lo+hi)*.5,bound,tangent,(hi-lo)*.5});
  };
  for(size_t i=0;i<points.size();++i)visit(i,false);
  for(auto i:retry)used[i]=false;
  for(auto i:retry)visit(i,true);
  return out;
}

std::vector<Track> Tracker::update(double stamp,const std::vector<Detection>& obs) {
  if (!std::isfinite(stamp) || stamp<=last_) return {};
  const double previous_scan=last_;
  last_=stamp;
  std::vector<std::tuple<double,size_t,size_t>> pairs;
  std::vector<int> degree(state_.size()), seen(obs.size());
  std::vector<size_t> nearby(state_.size(),obs.size());
  std::vector<int> owners(obs.size());
  // A fragment wider than a diameter along either axis cannot belong to
  // one cylinder. Keep it occupied without consuming a missing mover.
  const Vec body=Vec::Constant(cfg_.min_radius);
  auto fits=[&](Vec half){return half.maxCoeff()<=cfg_.min_radius+3*kRangeSigma;};
  for(size_t i=0;i<state_.size();++i) {
    auto& t=state_[i].track;
    t.trusted=false;
    const double dt=stamp-t.stamp;
    if(dt>cfg_.lost_after) {
      // Never extrapolate an expired filter into another active track.
      // A stopped mover can still occupy the very cell that would have
      // to be seen free to retire it. Look only near its last raw hit.
      if(t.moving) for(size_t j=0;j<obs.size();++j) {
        if((state_[i].last_detection-obs[j].p).norm()>std::min(cfg_.gate,2*cfg_.voxel))continue;
        nearby[i]=j;
        ++degree[i]; ++owners[j];
      }
      continue;
    }
    for(size_t j=0;j<obs.size();++j) {
      if(t.moving && !fits(obs[j].half_size))continue;
      // A surface midpoint cannot update a body-centre filter. Keep the
      // fragment in the association pool as a separate tentative return.
      if(state_[i].last_size==body && obs[j].half_size!=body)continue;
      const double d=(obs[j].p-t.p-dt*t.v).norm();
      if(d<=cfg_.gate+cfg_.max_speed*dt) {
        pairs.emplace_back(d,i,j);
        ++degree[i]; ++seen[j];
      }
    }
  }
  std::sort(pairs.begin(),pairs.end());
  std::vector<bool> used(obs.size()), matched(state_.size());
  for(auto [dist,i,j]:pairs) {
    if(matched[i] || used[j]) continue;
    matched[i]=true; used[j]=true;
    auto& f=state_[i];
    Track& t=f.track;
    const double dt=stamp-t.stamp;
    const bool consecutive=t.stamp==previous_scan;
    // Identical independent constant-velocity filters in x and y.
    Eigen::Matrix2d F;
    F<<1.,dt,0.,1.;
    const Vec g(.5*dt*dt,dt);
    const Eigen::Matrix2d pred=F*f.covariance*F.transpose()+
                                cfg_.acceleration*cfg_.acceleration*g*g.transpose();
    const Vec gain=pred.col(0)/(pred(0,0)+.0025);
    const Vec residual=obs[j].p-(t.p+dt*t.v);
    t.p+=dt*t.v+gain.x()*residual;
    t.v+=gain.y()*residual;
    f.covariance=pred-gain*pred.row(0);
    t.sigma=std::sqrt(std::max(0.,f.covariance(0,0)));
    t.stamp=stamp; ++t.hits;
    t.radius=std::max(t.radius,obs[j].radius);
    bool unique=degree[i]==1 && seen[j]==1;
    // A filtered velocity can persist for several scans after one jump.
    // Confirm only from successive, consistent measured displacements,
    // excluding centroid shifts along the observed surface.
    auto normal=[&](Vec v) -> Vec {return v-obs[j].tangent.dot(v)*obs[j].tangent;};
    const Vec step=normal(obs[j].p-f.last_detection);
    // A corner can reveal two longer faces at once. Count only translation
    // shared by both edges of the measured box along the displacement.
    const Vec change=(obs[j].half_size-f.last_size).cwiseAbs();
    // For a diffuse patch with no fitted centre or surface normal,
    // motion must also exceed the smaller observed half-width.
    const double uncertainty=obs[j].half_size!=body && obs[j].tangent.isZero()
                            ?obs[j].half_size.minCoeff():0.;
    const double shift=step.norm()-step.normalized().cwiseAbs().dot(change)-uncertainty;
    const bool sized=fits(obs[j].half_size) && fits(f.last_size);
    f.last_detection=obs[j].p;
    f.last_size=obs[j].half_size;
    if(unique && consecutive && sized && shift>=cfg_.motion_threshold*dt &&
       step.norm()<=(cfg_.max_speed+.2)*dt) {
      f.motion_steps=step.dot(f.last_step)>0 ? f.motion_steps+1 : 1;
      f.last_step=step;
    } else {
      f.motion_steps=0;
      f.last_step.setZero();
    }
    if(f.motion_steps>=std::max(1,cfg_.confirmation-1) &&
       t.v.norm()<=cfg_.max_speed+.2 && normal(t.v).norm()>=cfg_.motion_threshold)
      t.moving=true;
    f.quiet = unique && t.v.norm()<.05 ? f.quiet+1 : 0;
    // Reclassify only after repeated stationary observations. The raw
    // endpoint remains occupied and can immediately start a new track.
    if(f.quiet>=2*cfg_.confirmation)t.moving=false;
    t.trusted=t.moving && t.hits>=cfg_.confirmation && unique &&
              t.v.norm()<=cfg_.max_speed+.2 && dist<=cfg_.gate;
  }
  for(size_t i=0;i<state_.size();++i) {
    auto& f=state_[i];
    const size_t j=nearby[i];
    // Active associations have priority. Require one-to-one agreement
    // and never confuse a surface midpoint with a fitted cylinder centre.
    if(j==obs.size() || degree[i]!=1 || owners[j]!=1 || seen[j] ||
       !fits(obs[j].half_size) || (f.last_size==body)!=(obs[j].half_size==body) ||
       (obs[j].half_size-f.last_size).cwiseAbs().maxCoeff()>cfg_.voxel) {
      f.return_frames=0;
      continue;
    }
    // RayLayers keeps the raw return occupied while the old, untrusted
    // trajectory remains anchored to its last confirmed observation.
    used[j]=true;
    if(stamp-previous_scan>cfg_.lost_after || (obs[j].p-f.return_position).norm()>cfg_.voxel)
      f.return_frames=0;
    f.return_position=obs[j].p;
    f.clear_frames=0;
    if(++f.return_frames<std::max(2,cfg_.confirmation))continue;
    const int id=f.track.id;
    const double radius=std::max(f.track.radius,obs[j].radius);
    f=Filter{};
    f.track={id,stamp,obs[j].p,Vec::Zero(),radius,.05,true,false,1};
    f.last_detection=obs[j].p;
    f.last_size=obs[j].half_size;
  }
  for(size_t j=0;j<obs.size();++j) if(!used[j]) {
    Filter f;
    f.track={next_id_++,stamp,obs[j].p,Vec::Zero(),obs[j].radius,.05,false,false,1};
    f.last_detection=obs[j].p;
    f.last_size=obs[j].half_size;
    state_.push_back(f);
  }
  std::vector<Track> out;
  for(const auto& f:state_) out.push_back(f.track);
  return out;
}
void Tracker::observeFree(const std::function<bool(Vec)>& visible) {
  state_.erase(std::remove_if(state_.begin(),state_.end(),[&](Filter& f){
    const auto& t=f.track;
    if(f.return_frames || last_-t.stamp<=cfg_.lost_after || !visible(t.p)) {
      f.clear_frames=0;
      return false;
    }
    return ++f.clear_frames>=cfg_.confirmation;
  }),state_.end());
}
}  // namespace tgh
