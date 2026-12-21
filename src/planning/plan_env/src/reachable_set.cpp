#include "plan_env/reachable_set.h"
#include <algorithm>
namespace tgh {
double Reach::support(const Vec& n) const {
  const double v=p.dot(n)+rv*n.norm();
  const double acc=std::max(a.dot(n),b.dot(n))+ra*n.norm();
  return model==C1?v:model==C2?acc:std::min(v,acc);
}

Reach reach(const Track& t,double start,double end,Model request,const Limits& l) {
  Reach r;
  const double a=start-t.stamp,b=end-t.stamp;
  auto valid=[](double x) { return x>=0 && std::isfinite(x); };
  if (!valid(a) || !(b>=a && b<=l.horizon) || !valid(l.horizon)) {
    r.reason="uncovered"; return r;
  }
  if(!t.p.allFinite() || !valid(t.radius) || !valid(l.ep) || !valid(l.speed)) {
    r.reason="missing-speed-bound"; return r;
  }
  r.valid=true;
  r.model=C1;
  r.rv=l.ep+l.speed*b;
  r.p=r.a=r.b=t.p;
  if(request==C1) return r;
  if(!t.trusted || !t.v.allFinite() || !valid(l.ev) || !valid(l.accel)) {
    r.reason="untrusted-motion"; return r;
  }
  const double slope=t.v.norm()-l.speed-l.ev;
  double u=l.accel>0?std::clamp(slope/l.accel,a,b):(slope>0?b:a);
  // A positive maximum means the two disks are disjoint at some time,
  // even if the envelopes over the entire interval intersect.
  if(slope*u-.5*l.accel*u*u>2*l.ep+1e-10) {
    r.reason="inconsistent"; return r;
  }
  r.a=t.p+a*t.v; r.b=t.p+b*t.v;
  r.ra=l.ep+l.ev*b+.5*l.accel*b*b;
  r.model=request;
  return r;
}
}  // namespace tgh
