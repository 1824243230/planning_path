#include "plan_manage/passage_windows.h"
#include "bspline/non_uniform_bspline.h"
#include <algorithm>
#include <cmath>
#include <tuple>

namespace tgh {
Motion forecast(const Motion& measured,double time,const Profile& active,const Vehicle& car) {
  if(time<=measured.time)return measured;
  Motion out=measured;
  // Project a rate-limited change of speed and steering in the measured
  // frame. Use the bicycle arc, including its shorter endpoint chord.
  auto advance=[&](const Motion& target,double end) {
    const double step=end-out.time;
    const double next=out.speed+std::clamp(target.speed-out.speed,-car.max_acc*step,car.max_acc*step);
    const double angle=out.steering+std::clamp(target.steering-out.steering,
                                              -car.steering_rate*step,car.steering_rate*step);
    const double distance=.5*(out.speed+next)*step;
    const double steer=.5*(out.steering+angle);
    const double half=.5*distance*std::tan(steer)/car.wheel_base;
    const double chord=distance*(std::abs(half)<1e-9?1.:std::sin(half)/half);
    out.p+=chord*Vec(cos(out.yaw+half),sin(out.yaw+half));
    out.yaw+=2*half;
    out.speed=next;
    out.steering=angle;
    out.time=end;
    return out;
  };
  if(active.size()<2 || time<=active.front().time || measured.time>=active.back().time) {
    return advance(measured,time);
  }
  // The ROS clock can promote a reference before the next odometry
  // packet arrives. Coast only up to the handover, in the measured frame.
  if(out.time<active.front().time)advance(measured,active.front().time);
  const double dt=time-out.time;
  auto at=[&](double t) {
    auto it=std::upper_bound(active.begin(),active.end(),t,[](double t,const Motion& m){return t<m.time;});
    if(it==active.end())return active.back();
    const auto& a=it[-1];
    const double u=(t-a.time)/(it->time-a.time);
    return Motion{a.p+u*(it->p-a.p),a.yaw+u*std::remainder(it->yaw-a.yaw,2*M_PI),
                  a.speed+u*(it->speed-a.speed),a.steering+u*(it->steering-a.steering),t};
  };
  const auto a=at(out.time),b=at(time);

  // Keep the certified relative motion when tracking the active profile.
  // When lagging or overrunning it, the reference displacement and yaw
  // are no longer reachable merely by clamping the endpoint speed.
  if(std::abs(out.speed-a.speed)>1e-8 || std::abs(out.steering-a.steering)>1e-8) {
    // Endpoint interpolation would lose all motion on a short stop
    // if both the measured and final velocity happen to be zero.
    for(const auto& sample:active) {
      if(sample.time>=time)break;
      if(sample.time>out.time)advance(sample,sample.time);
    }
    return advance(b,time);
  }
  out.time=time;
  out.speed+=std::clamp(b.speed-out.speed,-car.max_acc*dt,car.max_acc*dt);
  out.steering+=std::clamp(b.steering-out.steering,-car.steering_rate*dt,car.steering_rate*dt);
  double diff=out.yaw-a.yaw;
  const Vec d=b.p-a.p;
  out.p+=Vec(cos(diff)*d.x()-sin(diff)*d.y(),sin(diff)*d.x()+cos(diff)*d.y());
  out.yaw+=std::remainder(b.yaw-a.yaw,2*M_PI);
  return out;
}

Profile sampleSpline(const Spline& s,double start,double wheel_base,double max_step) {
  const size_t n=s.points.size();
  const auto& t=s.knots;
  if(n<4 || t.size()!=n+4 || s.yaw.size()!=n || t[3]!=0 || !(t[4]>0) ||
     !std::isfinite(start) || !std::isfinite(wheel_base) || !(wheel_base>0) ||
     !std::isfinite(max_step) || !(max_step>0) || !std::is_sorted(t.begin(),t.end()) ||
     !std::all_of(t.begin(),t.end(),[](double v){return std::isfinite(v);}))return {};

  Eigen::MatrixXd points(n,2);
  for(size_t i=0;i<n;++i) {
    if(!s.points[i].allFinite() || !std::isfinite(s.yaw[i]) ||
       (i+1<n && t[i+4]<=t[i+1]) || (i+2<n && t[i+4]<=t[i+2]))return {};
    points.row(i)=s.points[i].transpose();
  }
  // Same de Boor evaluator and uniform yaw clock as TrajectoryHandover.
  using fast_planner::NonUniformBspline;
  NonUniformBspline position(points,3,t[4]);
  position.setKnot(Eigen::Map<const Eigen::VectorXd>(t.data(),t.size()));
  auto velocity=position.getDerivative();
  auto acceleration=velocity.getDerivative();
  NonUniformBspline yaw(Eigen::Map<const Eigen::VectorXd>(s.yaw.data(),n),3,t[n]/(n-3));
  Profile out;
  for(size_t i=3;i<n;++i) {
    const double dt=t[i+1]-t[i];
    if(dt==0)continue;
    // Keep pathological tiny step requests bounded before converting to int.
    const double subdivisions=std::ceil(dt/max_step);
    if(!(subdivisions>=1 && subdivisions+out.size()<=100000))return {};
    const int count=static_cast<int>(subdivisions);
    for(int j=i==3?0:1;j<=count;++j) {
      const double u=j==count?t[i+1]:t[i]+dt*(double(j)/count);
      const Vec p=position.evaluateDeBoorT(u);
      const Vec v=velocity.evaluateDeBoorT(u);
      const Vec a=acceleration.evaluateDeBoorT(u);
      const double heading=yaw.evaluateDeBoorT(u)[0], speed=v.norm(),time=start+u;
      const double turn=v.x()*a.y()-v.y()*a.x();
      const double steering=speed>1e-10?std::atan(wheel_base*turn/(speed*speed*speed)):0;
      if(!p.allFinite() || !a.allFinite() || !std::isfinite(heading) || !std::isfinite(speed) ||
         !std::isfinite(steering) || !std::isfinite(time) || (!out.empty() && time<=out.back().time))
        return {};
      out.push_back({p,heading,speed,steering,time});
    }
  }
  return out;
}

namespace {
// Different speed caps can give identical arrivals on short routes because
// they saturate the same braking or distance bound.
bool sameProfile(const Profile& a,const Profile& b) {
  constexpr double eps=1e-7;
  if(a.size()!=b.size())return false;
  for(size_t i=0;i<a.size();++i)
    if(std::abs(a[i].time-b[i].time)>eps || (a[i].p-b[i].p).norm()>eps ||
       std::abs(a[i].speed-b[i].speed)>eps || std::abs(a[i].steering-b[i].steering)>eps ||
       std::abs(std::remainder(a[i].yaw-b[i].yaw,2*M_PI))>eps)return false;
  return true;
}
}  // namespace

std::vector<Profile> windows(bool adaptive,double speed,double limit,int count,double grid,double max_delay,
                             const Propagate& propagate,const Passage& pass,double local_limit,
                             const std::function<bool()>& extend_wait) {
  std::vector<Profile> out;
  auto attempt=[&](double delay,double cap,bool continuing=false) {
    Profile p=propagate(delay,cap);
    if(p.size()<2)return false;
    for(size_t i=1;i<p.size();++i)
      if(!(p[i].time>p[i-1].time) || !pass(p[i-1],p[i]))return false;
    if(!continuing && std::none_of(out.begin(),out.end(),[&](const Profile& prev){
      return sameProfile(p,prev);
    }))out.push_back(std::move(p));
    return true;
  };
  if(count<=0 || grid<=0)return out;
  // A turn or a nearby side obstacle can clamp several requested caps
  // to the same value. Keep the original ratios for all distinct trials.
  const double fastest=std::min(limit,local_limit);
  bool previous=attempt(0,fastest);
  if(!adaptive || int(out.size())>=count) return out;
  for(double ratio:{.7,.45}) {
    if(ratio*limit>=fastest)continue;
    attempt(0,ratio*limit);
    if(int(out.size())>=count)return out;
  }
  // Intersect free intervals with attainable arrivals using complete sampled
  // speed profiles. Keep one representative per connected delay window.
  if(speed==0) {
    for(int i=1;i*grid<=max_delay+1e-8 && int(out.size())<count;++i) {
      // Every later departure includes the same stationary prefix.
      if(extend_wait && !extend_wait())break;
      previous=attempt(i*grid,fastest,previous);
    }
  }
  return out;
}
std::vector<std::pair<int,int>> schedule(int strategy,int routes,int count) {
  std::vector<std::pair<int,int>> moves;
  for(int j=0;j<(strategy==1?1:count);++j)
    for(int r=0;r<(strategy==3?routes:std::min(routes,1));++r)
      moves.emplace_back(r,j);
  return moves;
}
bool prefer(Rank a,Rank b,int current,double weight) {
  auto key=[&](Rank v) {return std::make_tuple(v.cost-weight*v.margin,v.branch!=current,v.branch);};
  return key(a)<key(b);
}
double slack(double upper,const std::function<bool(double)>& verify) {
  if(upper<=0 || !verify(0))return 0;
  double left=0,right=upper;
  for(int i=0;i<12;++i) {
    double mid=.5*(left+right);
    if(verify(mid))left=mid;
    else right=mid;
  }
  return left;
}
}  // namespace tgh
