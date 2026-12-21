#include <plan_manage/local_guide.h>
#include <algorithm>
#include <cmath>

namespace tgh {
namespace {
int state(const Grid& g, Vec p) {
  const Vec q=(p-g.origin)/g.resolution;
  if (!(q.x()>=0 && q.x()<g.nx && q.y()>=0 && q.y()<g.ny)) return -1;
  return g.at(int(q.x()),int(q.y()));
}

struct Side {
  double distance;
  int occupancy;
};

Side visible(const Grid& g, Vec p, Vec normal, double range) {
  const double step=.5*g.resolution;
  for (double d=step; d<range; d+=step) {
    const int occupancy=state(g,p+d*normal);
    if (occupancy!=0) return {d,occupancy};
  }
  return {range,0};
}

// The old segment and its three replacement legs enclose a trapezoid.
// Certify the ENTIRE continuous deformation, including the vehicle clearance.
// Use the outward normals and the distance to the enclosing rectangle.
bool visibleStrip(const Grid& g, Vec a, Vec axis, Vec side, double length,
                  double first, double last, double height, double clearance) {
  const double radius=clearance+g.resolution*std::sqrt(.5);
  Vec low=a, high=a;
  for (const auto& p : std::vector<Vec>{a+length*axis, a+first*axis+height*side,
                                                        a+last*axis+height*side}) {
    low=low.cwiseMin(p);
    high=high.cwiseMax(p);
  }
  const Vec begin=(low-g.origin-Vec::Constant(radius))/g.resolution;
  const Vec end=(high-g.origin+Vec::Constant(radius))/g.resolution;
  if (begin.x()<0 || begin.y()<0 || end.x()>=g.nx || end.y()>=g.ny) return false;
  const double in=radius*std::hypot(first,height);
  const double out=radius*std::hypot(length-last,height);
  for (int y=int(begin.y()); y<=int(end.y()); ++y)
    for (int x=int(begin.x()); x<=int(end.x()); ++x) {
      if (g.at(x,y)==0) continue;
      const Vec delta=g.center(x,y)-a;
      const double u=delta.dot(axis), v=delta.dot(side);
      // The strip is contained in [0,length] x [0,height]. A cell outside
      // the rounded corner of that box also clears the entire deformation.
      const double dx=std::max({-u,u-length,0.}), dy=std::max({-v,v-height,0.});
      if (dx*dx+dy*dy>radius*radius) continue;
      if (first*v-height*u>in || (length-last)*v-height*(length-u)>out) continue;
      return false;
    }
  return true;
}
}  // namespace

bool losingSightAtBend(const Scene& scene,const std::vector<Vec>& path,
                       const Limits& bounds,double distance,double reaction) {
  const auto& g=scene.grid;
  if(path.size()<3 || !(g.resolution>0) || g.cells.size()!=size_t(g.nx)*g.ny ||
     (path[1]-path.front()).norm()>distance)return false;
  for(const auto& t:scene.tracks) {
    // A slowing target still needs several measurements to confirm rest.
    // Do not rush around a divider that would cut off those observations.
    if(!t.moving || !t.trusted || t.stamp!=scene.stamp ||
       t.v.norm()>bounds.ev+bounds.accel*reaction)continue;
    const Vec ray=t.p-path[1];
    const double length=ray.norm()-t.radius-bounds.ep;
    if(length>0 && length<=distance &&
       visible(g,path[1],ray.normalized(),length).occupancy>0)return true;
  }
  return false;
}

std::vector<Vec> oncomingGuide(const Scene& scene,const std::vector<Vec>& path,Vec goal,
                               const Limits& bounds,double lookahead) {
  const auto& g=scene.grid;
  const double clearance=bounds.ego+bounds.extra;
  if(path.size()!=2 || g.nx<=0 || g.ny<=0 || !(g.resolution>0) || !goal.allFinite() ||
     g.cells.size()!=size_t(g.nx)*g.ny || !(clearance>0))return {};
  const Vec a=path.front(), edge=path.back()-a;
  const double length=edge.norm();
  if(!(length>4*clearance) || !std::isfinite(length))return {};
  const Vec axis=edge/length,normal(-axis.y(),axis.x());
  const Track* incoming=nullptr;
  double nearest=INFINITY;
  for(const auto& t:scene.tracks) {
    if(!t.moving || !t.trusted || t.stamp!=scene.stamp ||
       !(t.v.dot(axis)<-bounds.ev) || std::abs(t.v.dot(normal))>-t.v.dot(axis))continue;
    const Vec forward=-t.v.normalized(), lateral(-forward.y(),forward.x());
    const double gap=forward.dot(t.p-a);
    const double width=clearance+t.radius+bounds.ep;
    if(gap<=0 || gap>=nearest || forward.dot(t.p-goal)>width ||
       std::abs(lateral.dot(goal-t.p))>width)continue;
    incoming=&t;
    nearest=gap;
  }
  if(!incoming)return {};
  const auto& t=*incoming;
  const auto envelope=reach(t,t.stamp,t.stamp+lookahead,C3,bounds);
  if(!envelope.valid || envelope.model!=C3)return {};
  // Measure the displacement already achieved in the actor's frame.
  // Aim for lateral separation over a full observation/control cycle.
  const Vec forward=-t.v.normalized(), lateral(-forward.y(),forward.x());
  const double offset=lateral.dot(a-t.p);
  const double width=clearance+t.radius+std::min(envelope.rv,envelope.ra);
  const double sign=std::abs(offset)>clearance?std::copysign(1.,offset):-1.;
  for(double s:{sign,-sign}) {
    if(s!=sign && std::abs(offset)>clearance)break;
    const double first=std::max(3*clearance,(width-s*offset)/1.1);
    if(length<first+3*clearance)continue;
    const Vec side=s*normal;
    auto height=[&](double u) {
      return std::max(0.,(width-s*lateral.dot(a+u*axis-t.p))/forward.dot(axis));
    };
    // As the track approaches it can mask the end of the original ray.
    // Taper inside the observed prefix instead of cancelling the turn.
    const double span=std::min(length,first+2*width+3*clearance);
    for(double finish=span;finish>=first+clearance;finish-=clearance) {
      const double last=finish-clearance;
      const double entry=height(first),exit=height(last);
      if(!visibleStrip(g,a,axis,side,finish,first,last,std::max(entry,exit),clearance))continue;
      std::vector<Vec> guide{a,a+first*axis+entry*side};
      if(last>first)guide.push_back(a+last*axis+exit*side);
      if(finish<length)guide.push_back(a+finish*axis);
      guide.push_back(path.back());
      return guide;
    }
  }
  return {};
}

std::vector<Vec> localGuide(const Scene& scene, const std::vector<Vec>& path,
                            double clearance) {
  const auto& g=scene.grid;
  if (path.size()<2 || g.nx<=0 || g.ny<=0 || !(g.resolution>0) ||
      !std::isfinite(g.resolution) || !std::isfinite(clearance) || clearance<=0 ||
      g.cells.size()!=size_t(g.nx)*g.ny) return path;
  // Express the lookahead and the dead band in vehicle and cell dimensions.
  // Only the first sustained one-sided constriction needs a local correction.
  const double step=g.resolution;
  const double range=std::min(10*clearance,step*(g.nx+g.ny));
  double remaining=2*range;
  for (size_t k=1; k<path.size() && remaining>0; ++k) {
    const Vec a=path[k-1], delta=path[k]-a;
    double length=std::min(remaining,delta.norm());
    if (!a.allFinite() || !delta.allFinite()) return path;
    remaining-=length;
    if (length<2*clearance) continue;
    const Vec axis=delta.normalized(), normal(-axis.y(),axis.x());
    // EGVG may subdivide a turn into very short collinear segments.
    // Measure its lateral displacement over physical lookahead, rather
    // than depending on the sampling density of the next graph edge.
    double turn=0,look=4*clearance;
    for(size_t i=k+1;i<path.size() && look>0;++i) {
      const Vec edge=path[i]-path[i-1];
      const double span=edge.norm();
      if(span==0)continue;
      turn+=normal.dot(edge)*std::min(1.,look/span);
      if(std::abs(turn)>clearance)break;
      look-=span;
    }
    double begin=0, end=0, offset=0, sign=0, nearest=range;
    bool shadow=false, object=false;
    const auto crossingBeyond=[&](const Track& t) {
      return t.moving && t.trusted && (t.p-a).dot(axis)>begin+clearance+t.radius &&
             std::abs(t.v.dot(normal))>std::abs(t.v.dot(axis));
    };
    for (double s=0; s<=length; s+=step) {
      const Vec p=a+s*axis;
      if (state(g,p)!=0) {
        // Leave enough room to rejoin the original path in visible space.
        length=s-2*clearance;
        break;
      }
      const Side left=visible(g,p,normal,range);
      const Side right=visible(g,p,-normal,range);
      const double shift=.5*(left.distance-right.distance);
      const Side near=shift>0?right:left;
      const bool biased=near.distance<4*clearance &&
                        std::abs(shift)>std::max(clearance,2*step);
      if (!biased || sign*shift<0) {
        if (sign && end-begin>=std::max(step,.4*clearance)) break;
        sign=0;
        if (!biased) continue;
      }
      if (!sign) {
        sign=std::copysign(1.,shift);
        begin=s;
        offset=std::abs(shift);
        nearest=near.distance;
        shadow=object=false;
      }
      if (near.occupancy<0) shadow=true;
      if (near.occupancy>0) {
        const Vec hit=p-sign*near.distance*normal;
        for (const auto& track:scene.tracks) {
          if ((hit-track.p).norm()>track.radius+step || crossingBeyond(track)) continue;
          // An existing bend around this face already selects its passing
          // side, even when the tracker also reports the divider as static.
          if (track.moving || sign*turn>=-clearance) object=true;
        }
      }
      end=s;
      nearest=std::min(nearest,near.distance);
      offset=std::max(offset,std::abs(shift));
    }
    if (!sign || end-begin<std::max(step,.4*clearance)) continue;
    // A shortcut can end just before the divider's shadow. If the
    // measured constriction reaches an existing bend around this face,
    // open the approach now. A straight route still requires a shadow.
    const bool bend=sign*turn < -clearance;
    const bool approaching=bend && begin>clearance && end+step>=delta.norm();
    if ((!shadow && !approaching) || object) return path;
    // A lead vehicle and its shadow are a timing problem. Do not create an
    // overtaking guide in response to the transient edge of its scan.
    for (const auto& track:scene.tracks) {
      if (!track.moving || crossingBeyond(track)) continue;
      const Vec d=track.p-a;
      if (d.dot(axis)>=-track.radius && d.dot(axis)<=end+clearance+track.radius &&
          std::abs(d.dot(normal))<=track.radius+clearance) return path;
    }
    const double approach=std::max(clearance,begin-2*clearance);
    const Vec side=sign*normal;
    // On a straight approach each new scan already includes the space
    // gained since the previous turn. Add only the missing side clearance.
    if (!bend) offset=std::min(offset,4.5*clearance-nearest);
    // Prefer a gradual return. An obstacle on the opposite side farther
    // along the corridor may instead require tapering just past the corner.
    enum Taper { gradual, at_corner, on_approach };
    const double decrement=bend?clearance:.5*clearance;
    for (double amplitude=offset; amplitude>clearance; amplitude-=decrement) {
      for (Taper taper : {gradual,at_corner,on_approach}) {
        double first=approach, height=amplitude;
        double last=std::min(length-clearance,taper==gradual?end+clearance:begin);
        if (!bend) {
          // Start the return as soon as the offset is reached if the
          // approach is short. Avoid a near-perpendicular departure.
          first=std::max(first,height/.85);
          if (first>length-clearance) continue;
          last=std::max(last,first);
        }
        double finish=std::min(length,last+(taper==gradual?2*height:height));
        if (taper==on_approach) {
          // If the unmodified segment grazes a shadow, try only its
          // approach. Limit both grades before certifying the shorter strip.
          finish=std::min(length,begin+clearance);
          height=std::min({height,.5*finish,finish-first});
          if (height<=clearance) continue;
          first=std::max(first,height);
          last=std::max(first,std::min(begin,finish-height));
        } else if (bend) {
          // Reserve forward travel for the entry turn. A short incoming
          // leg limits the offset instead of forcing a near-lateral turn.
          const double grade=std::sqrt(.5);
          height=std::min(height,grade*last);
          if (height<=clearance) continue;
          first=std::max(first,std::min(last,height/grade));
        }
        if (last<first || !visibleStrip(g,a,axis,side,finish,first,last,height,clearance)) continue;
        auto guide=path;
        std::vector<Vec> insert{a+first*axis+height*side};
        if (last>first+1e-8) insert.push_back(a+last*axis+height*side);
        if (finish+1e-8<delta.norm()) insert.push_back(a+finish*axis);
        guide.insert(guide.begin()+k,insert.begin(),insert.end());
        return guide;
      }
    }
    // A point-robot connector can end too close to the inside corner
    // for a car. Keep the vertex as topology guidance, but certify a
    // smaller triangle strictly before it to start the turn in time.
    if(bend) {
      for(double finish=length-step;finish>2*clearance;finish-=step) {
        const double height=std::min(offset,finish/3);
        const double peak=finish-.5*height;
        if(height<=clearance)break;
        if(!visibleStrip(g,a,axis,side,finish,peak,peak,height,clearance))continue;
        auto guide=path;
        guide.insert(guide.begin()+k,{a+peak*axis+height*side,a+finish*axis});
        return guide;
      }
    }
    return path;
  }
  return path;
}

std::vector<Vec> rolloutGuide(const Scene& scene,const std::vector<Vec>& path,double clearance) {
  auto guide=localGuide(scene,path,clearance);
  const auto& g=scene.grid;
  // After clearing a bend, the straight connector can graze a stopped
  // target's shadow. Recover lateral space before drawing alongside it.
  // Leave moving targets, blocked centerlines and ambiguous gaps to the
  // existing time-window search. Never replace an existing turn.
  if(path.size()==2 && guide.size()==2 && clearance>0 && g.resolution>0 &&
     g.cells.size()==size_t(g.nx)*g.ny && (path.back()-path.front()).norm()>4*clearance) {
    const Vec a=path.front(), axis=(path.back()-a).normalized();
    const Vec normal(-axis.y(),axis.x());
    const double room=3*clearance;
    double offset=0,peak=0;
    for(const auto& t:scene.tracks) {
      const Vec d=t.p-a;
      const double u=d.dot(axis),v=d.dot(normal),gap=std::abs(v)-t.radius;
      if(!(u>0 && u<2*room && gap<room))continue;
      if(t.moving || t.stamp!=scene.stamp || t.hits<3 || gap<=clearance || offset!=0)return guide;
      const double sign=std::copysign(1.,v);
      const auto face=visible(g,a+u*axis,sign*normal,std::abs(v)+g.resolution);
      if(face.occupancy!=1 || face.distance<gap-g.resolution)continue;
      // Subtract clearance already gained and taper as the target passes.
      // Bound both entry and return slopes by one in two.
      peak=std::max(2*clearance,u);
      offset=-sign*std::min(clearance,room-gap)*std::min(1.,u/(2*clearance));
    }
    const double finish=peak+2*clearance;
    if(std::abs(offset)>g.resolution && finish<(path.back()-a).norm()) {
      const Vec side=std::copysign(1.,offset)*normal;
      if(visible(g,a+.5*peak*axis,side,room).occupancy==0 &&
         visibleStrip(g,a,axis,side,finish,peak,peak,std::abs(offset),clearance))
        return {a,a+peak*axis+offset*normal,a+finish*axis,path.back()};
    }
  }
  // A shortcut alongside an observed divider often grazes its inner
  // face and has little heading change. Look across the next vertex
  // before the entry turn ends. Require a sustained, measured gap on
  // both sides so that an occlusion alone cannot select a passing side.
  if(path.size()>2 && guide[1]==path[1] && g.resolution>0 &&
     g.cells.size()==size_t(g.nx)*g.ny && clearance>0) {
    const Vec a=path[0],edge=path[1]-a;
    const double L=edge.norm();
    if(L>2*clearance && L<6*clearance) {
      const Vec axis=edge/L,normal(-axis.y(),axis.x());
      double offset=0,run=0;
      const double h=g.resolution;
      for(double s=0;s<L+2*clearance;s+=h) {
        const Vec p=a+s*axis;
        const auto left=visible(g,p,normal,8*clearance);
        const auto right=visible(g,p,-normal,8*clearance);
        const double shift=.5*(left.distance-right.distance);
        if(left.occupancy!=1 || right.occupancy!=1 ||
           std::min(left.distance,right.distance)>2*clearance ||
           std::abs(shift)<clearance || shift*offset<0) {
          offset=run=0;
          continue;
        }
        offset=shift;
        run+=h;
        if(run<.5*clearance)continue;
        const double peak=.75*L;
        const double height=std::min({std::abs(offset),.5*peak,1.5*clearance});
        const Vec side=std::copysign(1.,offset)*normal;
        // Keep the point connector in the same visible homotopy. Only
        // the approach is a vehicle-width guide. Its return to a raw
        // graph vertex still requires the independent swept C3 check.
        const Vec entry=peak*axis+height*side;
        if(visibleStrip(g,a,axis,side,L,peak,peak,height,0.) &&
           visibleStrip(g,a,entry.normalized(),Vec(-entry.y(),entry.x()).normalized(),
                        entry.norm(),0,entry.norm(),0,clearance)) {
          guide.insert(guide.begin()+1,a+entry);
        }
        break;
      }
    }
  }
  if(path.size()==2 && guide.size()>2) {
    // On a direct connection use the middle of the certified strip.
    // Following its outer edge on every replan accumulates displacement
    // and can leave no room to rejoin. Keep the full offset at a bend.
    const Vec axis=(path.back()-path.front()).normalized();
    // A crossing actor beyond the corner may stop on the open side.
    // Keep a return path by limiting the extra offset to one footprint.
    const Vec normal(-axis.y(),axis.x());
    const bool constrained=std::any_of(scene.tracks.begin(),scene.tracks.end(),[&](const Track& t) {
      const Vec d=t.p-path.front();
      const double side=d.dot(normal)*normal.dot(guide[1]-path.front());
      return d.dot(axis)>0 && d.dot(axis)<(path.back()-path.front()).norm() &&
        ((t.moving && std::abs(t.v.dot(normal))>std::abs(t.v.dot(axis))) ||
         (!t.moving && side>0 && std::abs(d.dot(normal))<=4*clearance+t.radius));
    });
    double limit=clearance;
    if(constrained) {
      // As the car opens its view around the corner, subtract the
      // clearance already gained from the requested lateral motion.
      const Vec side=std::copysign(1.,normal.dot(guide[1]-path.front()))*normal;
      double nearest=3*clearance;
      const double length=std::min(10*clearance,(path.back()-path.front()).norm());
      for(double s=0;s<=length;s+=scene.grid.resolution)
        nearest=std::min(nearest,visible(scene.grid,path.front()+s*axis,-side,nearest).distance);
      limit=std::clamp(2.5*clearance-nearest,0.,clearance);
    }
    for(size_t i=1;i+1<guide.size();++i) {
      const Vec projection=path.front()+axis.dot(guide[i]-path.front())*axis;
      Vec offset=.5*(guide[i]-projection);
      if(constrained && offset.norm()>limit)offset=limit*offset.normalized();
      guide[i]=projection+offset;
    }
  }
  return guide;
}
}  // namespace tgh
