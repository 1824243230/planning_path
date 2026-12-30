#include "path_searching/timed_search.h"
#include "path_searching/dubins.h"
#include <algorithm>

namespace tgh {
namespace {
Vec direction(double yaw) {return {std::cos(yaw),std::sin(yaw)};}
constexpr double lateral_fraction=.65;
double preview(double speed) {return std::clamp(.6+speed*.45,.6,1.45);}
double curvature(const Motion& state,Vec target) {
  const Vec d=target-state.p;
  return 2*d.dot(direction(state.yaw+M_PI/2))/std::max(.04,d.squaredNorm());
}
Vec lookahead(const std::vector<Vec>& p,double s) {
  for(size_t i=1;i<p.size();++i) {
    double len=(p[i]-p[i-1]).norm();
    if(len>0 && s<len) return p[i-1]+(p[i]-p[i-1])*(s/len);
    s-=len;
  }
  return p.back();
}
}

StateKey TimedSearch::key(const Motion& s) const {
  return {llround(s.p.x()/.05),llround(s.p.y()/.05),llround(std::remainder(s.yaw,2*M_PI)/.04),
          llround(s.speed/.05),llround(s.steering/.05),llround(s.time/grid_)};
}

bool TimedSearch::advance(const Motion& a,double speed,double steering,double dt,Motion& end) const {
  if(!(dt>0 && std::isfinite(a.time) && std::isfinite(a.time+dt) &&
       speed>=0 && speed<=car_.max_vel && a.speed>=0 &&
       a.speed<=car_.max_vel && std::abs(speed-a.speed)<=dt*car_.max_acc+1e-9 &&
       std::abs(a.steering)<=car_.steering && std::abs(steering)<=car_.steering &&
       std::abs(steering-a.steering)<=dt*car_.steering_rate+1e-9))
    return false;
  double distance=(speed+a.speed)*dt*.5;
  double turn=distance*std::tan(steering)/car_.wheel_base;
  if(!(std::abs(turn)<M_PI) || !a.p.allFinite() || !std::isfinite(a.yaw))return false;
  double scale=std::abs(turn)<1e-9?1.:std::sin(turn*.5)/(turn*.5);
  end={a.p+direction(a.yaw+.5*turn)*(distance*scale),a.yaw+turn,speed,steering,a.time+dt};
  // The intersection of the endpoint tangents bounds the complete arc.
  Vec tip=a.p+direction(a.yaw)*(distance*scale*.5/std::cos(.5*turn));
  return check_({a.p,tip,end.p},a.time,end.time);
}

bool TimedSearch::connect(const Motion& a,Vec goal,double yaw) const {
  if(!(a.speed>0 && grid_>0))return false;
  double first[]={a.p.x(),a.p.y(),a.yaw},last[]={goal.x(),goal.y(),yaw};
  DubinsPath::DubinsPath path;
  if(DubinsPath::dubins_init(first,last,car_.radius(),&path))return false;
  Motion cur=a;
  double offset=0;
  for(double segment:path.param) {
    double length=segment*path.rho;
    if(length<1e-8) continue;
    double q[3],k;
    if(DubinsPath::dubins_path_sample(&path,offset+.5*length,q,&k))return false;
    int steps=std::max(1,int(std::ceil(length/(grid_*a.speed))));
    for(int j=0;j<steps;++j) {
      Motion next;
      if(!advance(cur,a.speed,std::atan(k*car_.wheel_base),length/(steps*a.speed),next))return false;
      cur=next;
    }
    offset+=length;
  }
  return (cur.p-goal).norm()<1e-5 && std::abs(std::remainder(cur.yaw-yaw,2*M_PI))<1e-5;
}

std::vector<Motion> TimedSearch::wait(Motion state,double duration) const {
  if(state.speed!=0 || !(grid_>0 && duration>=grid_))return {};
  std::vector<Motion> out{state};
  for(int i=0;i<std::ceil(duration/grid_-1e-9);++i) {
    Motion next;
    if(!advance(state,0,state.steering,grid_,next))return {};
    out.push_back(state=next);
  }
  return out;
}

// Limit the requested speed before the steering clamp flattens a turn.
// The longitudinal rollout still enforces the acceleration/braking ramp.
double TimedSearch::entrySpeed(const Motion& start,const std::vector<Vec>& guide) const {
  if(guide.size()<2)return 0.;
  const double k=std::abs(curvature(start,lookahead(guide,preview(start.speed))));
  if(k<1e-9)return car_.max_vel;
  return std::min(car_.max_vel,std::sqrt(lateral_fraction*car_.max_acc/k));
}

std::vector<Motion> TimedSearch::follow(Motion start,const std::vector<Vec>& guide,double speed,
                                        double delay,double horizon,double dt,double brake) const {
  if(guide.size()<2 || !(grid_>0 && dt>=grid_ && delay>=0 && horizon>delay &&
     brake>0 && brake<=car_.max_acc && speed>0 && speed<=car_.max_vel) ||
     (delay>0 && start.speed!=0) || std::abs(dt/grid_-round(dt/grid_))>1e-6) return {};
  int n=int(std::floor(horizon/dt+1e-8)), holds=int(std::ceil(delay/dt-1e-8));
  if(n<=holds+1 || n>1000)return {};
  double length=0;
  for(size_t i=1;i<guide.size();++i) length+=(guide[i]-guide[i-1]).norm();
  // Intersect forward acceleration and backward stoppability envelopes.
  const double acc=std::min(.82*car_.max_acc,brake);
  // All horizon and speed trials share the zero-speed wait prefix.
  // Each trial overwrites the moving part through its own terminal index n.
  std::vector<double> v(n+1);
  v[0]=start.speed;
  auto profile=[&](double cap) {
    double sum=0;
    for(int i=holds+1;i<=n;++i) {
      v[i]=std::max(v[i-1]-brake*dt,std::min({cap,v[i-1]+acc*dt,(n-i)*brake*dt}));
      sum+=dt*.5*(v[i]+v[i-1]);
    }
    return sum;
  };
  if(start.speed!=0 && profile(0)>length+1e-5)return {};
  const double distance=profile(speed);
  if(v[n]>1e-6)return {};
  if(distance>length) {
    // The horizon is a maximum. Repeatedly stretching a short remaining
    // approach to the full horizon makes the car converge asymptotically
    // without ever reaching the stop. Find the first reachable terminal
    // grid time, retaining any required wait and the full braking ramp.
    int lower=std::max(holds+2,int(std::ceil(start.speed/(brake*dt))));
    int upper=n;
    while(lower<upper) {
      n=(lower+upper)/2;
      const double trial=profile(speed);
      if(v[n]<=1e-6 && trial>=length)upper=n;
      else lower=n+1;
    }
    n=upper;
    double l=0,r=speed;
    for(int j=0;j<30;++j) {
      double mid=.5*(l+r);
      if(profile(mid)>length) r=mid;
      else l=mid;
    }
    profile(l);
  }
  // Retain just the winning states of each layer. Parent indices let us
  // reconstruct one path without copying every prefix on each expansion.
  constexpr size_t width=5;
  struct Node {Motion state;double cost;size_t parent;};
  struct Proposal {StateKey key;Node node;};
  std::vector<Node> history;
  history.reserve(1+width*n);
  history.push_back({start,0.,0});
  size_t first=0;
  std::vector<Proposal> next;
  next.reserve(3*width);
  double arc=0;
  for(int i=1;i<=n;++i) {
    const double ds=dt*.5*(v[i]+v[i-1]);
    const Vec center=lookahead(guide,arc+ds);
    // All parents enter this layer at v[i-1] and exit at v[i].
    const bool prefer_straight=v[i-1]<1e-6 || n-i<=1;
    const Vec target=prefer_straight ? center : lookahead(guide,arc+preview(v[i]));
    const double limit=prefer_straight ? 0. : std::min(car_.steering,
        std::atan(lateral_fraction*car_.max_acc*car_.wheel_base/std::max(.1,v[i]*v[i])));
    double base_step=.25*car_.steering_rate*dt;
    if(v[i-1]<.25 && v[i]>v[i-1])base_step*=std::clamp(v[i-1]/1.4,.1,1.);
    next.clear();
    for(size_t parent=first;parent<history.size();++parent) {
      const auto& node=history[parent];
      const auto& a=node.state;
      const double best=prefer_straight ? 0. :
          std::clamp(std::atan(car_.wheel_base*curvature(a,target)),-limit,limit);
      double step=base_step;
      if(std::abs(a.steering)>step*(n-i))step=std::min(car_.steering_rate*dt,std::abs(a.steering)/std::max(1,n-i));
      const double straight=step*std::max(0,n-i-1);
      std::array<double,3> tried;
      auto end=tried.begin();
      for(double control:{best,0.,a.steering}) {
        double steer=std::clamp(control,a.steering-step,a.steering+step);
        steer=std::clamp(steer,-straight,straight);
        // Clamps can produce identical controls, even on a rejected arc.
        // Never share results across parents, times or merely similar arcs.
        if(std::find(tried.begin(),end,steer)!=end)continue;
        *end++=steer;
        Motion cur;
        if(!advance(a,v[i],steer,dt,cur))continue;
        double cost=node.cost+(center-cur.p).squaredNorm()+.08*std::pow(steer-best,2)
                   +.02*std::pow(steer-a.steering,2);
        const auto index=key(cur);
        auto it=std::find_if(next.begin(),next.end(),[&](const Proposal& p){return p.key==index;});
        if(it==next.end())next.push_back({index,{cur,cost,parent}});
        else if(it->node.cost<=cost)continue;
        else it->node={cur,cost,parent};
        if(std::abs(best)<1e-6 && std::abs(a.steering)<1e-6)break;
      }
    }
    if(next.empty())return {};
    // Match the original stable cost sort over lexicographically ordered keys.
    std::sort(next.begin(),next.end(),[](const Proposal& a,const Proposal& b){
      if(a.node.cost!=b.node.cost)return a.node.cost<b.node.cost;
      return a.key<b.key;
    });
    first=history.size();
    for(size_t j=0;j<std::min(width,next.size());++j)history.push_back(next[j].node);
    arc+=ds;
  }
  std::vector<Motion> path(n+1);
  for(int i=n;i>=0;--i) {
    path[i]=history[first].state;
    first=history[first].parent;
  }
  return path;
}
}  // namespace tgh
