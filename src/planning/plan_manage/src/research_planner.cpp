#include "plan_manage/research_planner.h"
#include "plan_manage/local_guide.h"
#include <algorithm>
#include <tuple>

namespace tgh {
namespace {
using Clock=std::chrono::steady_clock;

double duration(const Spline& s) { return s.knots[s.points.size()]-s.knots[3]; }

// A scan can be late. Even then, a rolling handover needs enough
// space to revoke at the next monitor tick using the *same* snapshot.
// Evaluate the clamped cubic and its tangent directly. The midpoint
// of the discrete rollout is not a sample of that curve.
bool rollingReserve(const Spline& s,const Motion& start,const Config& c,Occupancy& field) {
  if(s.points.size()!=4 || start.speed<=0)return true;
  if(!brakingSweep(start,start.time,c,field))return false;
  const double T=duration(s);
  if(!(T>0))return false;
  const double dt=std::min(T,Config::monitor_period);
  const double u=dt/T,v=1-u;
  const auto& p=s.points;
  Motion next=start;
  next.time+=dt;
  next.p=v*v*v*p[0]+3*u*v*v*p[1]+u*u*(3*v+u)*p[2];
  next.speed=3*(v*v*(p[1]-p[0])+2*u*v*(p[2]-p[1])).norm()/T;
  next.steering=0;
  return brakingSweep(next,next.time,c,field);
}

// A compact side return may start crossing before the tracker can
// confirm motion. Use its lateral clearance as a longitudinal stopping
// distance target for the rollout, never as a collision certificate.
double sideApproachSpeed(const Scene& scene,const Route& route,const Config& c,double preview) {
  double limit=c.car.max_vel;
  if(route.path.size()!=2 || route.turn || route.user_goal || c.brake<=0)return limit;
  const Vec leg=route.path.back()-route.path.front();
  const double length=leg.norm();
  if(!(length>0))return limit;
  const Vec axis=leg/length,normal(-axis.y(),axis.x());
  const double response=c.grid+c.reaction+c.bounds.timing;
  const double lost=c.brake*response;
  for(const auto& t:scene.tracks) {
    if(t.moving || t.stamp!=scene.stamp || t.hits<3 ||
       t.radius>c.bounds.hidden_radius+c.bounds.ep)continue;
    const Vec d=t.p-route.path.front();
    if(d.dot(axis)<=0 || d.dot(axis)>std::min(length,preview))continue;
    const double gap=std::abs(d.dot(normal))-t.radius-c.bounds.ego-c.bounds.extra;
    if(gap<=0 || gap>c.bounds.ep+c.bounds.speed*(response+c.hold+c.age))continue;
    // Invert v * response + v^2/(2*brake). The grid-sized floor keeps
    // low-speed observation possible, subject to full C3 verification.
    const double room=std::max(scene.grid.resolution,gap-c.bounds.ep);
    limit=std::min(limit,std::sqrt(lost*lost+2*c.brake*room)-lost);
  }
  return limit;
}
}  // namespace

// A detection beyond an observation stop can become a moving track on
// the next scan. Keep a speed-only reserve along the approach until
// confirmation. Its estimated heading cannot select a passing side.
bool observationStop(Occupancy& field,const Config& c,const Route& route,
                     const Spline& s,double begin,double delay) {
  if(!route.user_goal || route.path.size()!=2 || c.variant!="standard" || c.strategy==1)return true;
  if(s.points.size()<4 || s.knots.size()!=s.points.size()+4)return false;
  const auto& scene=field.scene;
  const Vec axis=(route.path.back()-route.path.front()).normalized();
  const Vec normal(-axis.y(),axis.x());
  const double elapsed=begin+duration(s)+c.hold+c.bounds.timing+delay-scene.stamp;
  for(const auto& t:scene.tracks) {
    const Vec d=t.p-route.path.back();
    const double radius=t.radius+c.bounds.ego+c.bounds.extra+c.bounds.ep;
    if(t.moving || t.stamp!=scene.stamp || d.dot(axis)<0 ||
       std::abs(d.dot(normal))>radius || -t.v.dot(axis)*c.control_timeout<=t.sigma)continue;
    if((t.p-s.points.back()).dot(axis)<=radius+c.bounds.speed*elapsed) {
      field.reason="approaching-detection";
      field.blocker=t.id;
      field.conflict_time=begin+duration(s)+delay;
      field.conflict_cell=t.p;
      return false;
    }
  }
  return true;
}

namespace {
Spline seedSpline(const Profile& path,const Config& c,const Vec& goal) {
  Spline s;
  const auto& a=path.front();
  const double dt=path[1].time-a.time;
  // Integrate the quadratic Bezier speed controls [v0, v1, 0] over
  // exactly two grid steps. Its acceleration is a convex combination
  // of (v1-v0)/dt and -v1/dt, both bounded by the timed rollout.
  // The first tangent matches the handover even at a rolling start.
  const bool rolling=c.variant=="standard" && c.strategy!=1 &&
                     a.speed>0 && 2*dt<=c.reaction+1e-8;
  // A straight, rotated spline can have round-off in v x a when
  // sampled. Use the same angular tolerance as TimedSearch::advance.
  if(path.size()==3 && (a.speed==0 || rolling) && path.back().speed==0 && path[1].speed>0 &&
     std::abs(a.steering)<=1e-9 && path[1].steering==0 && path.back().steering==0) {
    const Vec step=(2*dt/3)*Vec(cos(a.yaw),sin(a.yaw));
    const Vec tangent=a.p+a.speed*step;
    const Vec end=tangent+path[1].speed*step;
    s.points={a.p,tangent,end,end};
    s.knots={0,0,0,0,2*dt,2*dt,2*dt,2*dt};
    return s;
  }
  if(path.size()==2 && a.speed==0 && path.back().speed==0) {
    s.points={a.p,a.p,path.back().p,path.back().p};
    s.knots={0,0,0,0,dt,dt,dt,dt};
    return s;
  }
  Vec v=dt*a.speed*Vec(cos(a.yaw),sin(a.yaw));
  // Match measured heading, velocity and lateral acceleration exactly
  // at the cubic handover knot. Forces steering continuity at nonzero speed.
  const double curvature=std::tan(a.steering)/c.car.wheel_base;
  const Vec lateral=dt*dt*a.speed*a.speed*curvature*
                    Vec(-sin(a.yaw),cos(a.yaw));
  s.points.reserve(path.size()+3);
  s.knots.reserve(path.size()+7);
  s.points={a.p-v+lateral/3,a.p-lateral/6,a.p+v+lateral/3};
  // Q2-Q1 includes half the lateral increment. Accumulate the rollout's
  // heading changes from that edge, retaining the measured handover turn.
  const double offset=std::atan(.5*dt*a.speed*curvature);
  // A straight rollout integrates v0 with half weight, whereas Q2 above
  // already advances a full v0*dt. At a terminal stop, blend the remaining
  // velocity controls toward the fastest bounded stop to remove the excess.
  // Both sequences start at v0 and end at zero, so the blend preserves
  // the handover and the speed and acceleration bounds.
  auto lower=[&](size_t i){return std::max(0.,a.speed-i*dt*c.car.max_acc);};
  double blend=0;
  if(a.speed>0 && path.back().speed<=1e-9 && (path.back().p-goal).norm()<1e-7 &&
     std::all_of(path.begin(),path.end(),[](const Motion& p){return std::abs(p.steering)<1e-9;})) {
    double room=0;
    for(size_t i=1;i<path.size();++i)room+=path[i].speed-lower(i);
    if(room>0)blend=std::min(1.,.5*a.speed/room);
  }
  for(size_t i=1;i<path.size();++i) {
    const auto& p=path[i];
    const double tangent=p.yaw+offset;
    const double speed=blend>0 ? (1-blend)*p.speed+blend*lower(i) : p.speed;
    s.points.push_back(s.points.back()+dt*speed*Vec(cos(tangent),sin(tangent)));
  }
  // A terminal speed of zero repeats the last control once. The third
  // copy fixes terminal position, velocity and acceleration.
  s.points.push_back(s.points.back());
  for(int i=0;i<int(s.points.size())+4;++i)s.knots.push_back((i-3)*dt);
  return s;
}

bool corridor(const Spline& s,double start,Occupancy& field,Model model,std::vector<Cell>& cells) {
  cells.clear();
  for(size_t i=3;i<s.points.size();++i) {
    double a=start+s.knots[i]-s.knots[3],b=start+s.knots[i+1]-s.knots[3];
    if(a==b)continue;
    cells.emplace_back();
    if(!field.check({s.points.begin()+i-3,s.points.begin()+i+1},a,b,model,
                    model==C0?nullptr:&cells.back()))return false;
  }
  return true;
}

// A safe braking prefix can still turn away from the route. Compare
// with the point at equal travelled distance on the original polyline,
// not the final goal, which can lie behind a necessary detour.
bool progress(const Profile& path,const Route& route) {
  double d=0;
  for(size_t i=1;i<path.size();++i)d+=(path[i].p-path[i-1].p).norm();
  if(d<1e-7 || route.path.size()<2)return false;
  Vec target=route.path.front();
  for(size_t i=1;i<route.path.size() && d>0;++i) {
    Vec leg=route.path[i]-target;
    const double length=leg.norm();
    if(length>0)target+=std::min(d/length,1.)*leg;
    d-=length;
  }
  // A positive projection still advances while rejoining at a steep
  // angle. Distance to this short lookahead would impose a 60 degree
  // cutoff even for a collision-free turn back toward the guide.
  return (path.back().p-path.front().p).dot(target-path.front().p)>0;
}

double score(Candidate& v,const Job& j) {
  double risk=0,jerk=0,travelled=0;
  for(size_t i=1;i<v.profile.size();++i) {
    const auto& p=v.profile[i];
    double dt=p.time-v.profile[i-1].time;
    travelled+=(p.p-v.profile[i-1].p).norm();
    for(const auto& t:j.scene->tracks) if(t.moving) {
      double clearance=(p.p-t.p-t.v*(p.time-t.stamp)).norm()-j.config.bounds.ego-t.radius;
      risk+=dt*std::exp(-std::max(0.,clearance));
    }
  }
  const auto& s=v.spline;
  // Differentiate using actual knot spacings, including clamped end
  // knots. The third derivative of each nonzero cubic span is constant.
  auto derivative=s.points;
  for(int degree=3;degree>0;--degree) {
    for(size_t i=0;i+1<derivative.size();++i) {
      const double dt=s.knots[i+4]-s.knots[i+4-degree];
      if(dt<=0)continue;
      derivative[i]=degree*(derivative[i+1]-derivative[i])/dt;
      if(degree==1)jerk+=dt*derivative[i].squaredNorm();
    }
    derivative.pop_back();
  }
  // Project onto the traversed portion of the guide only. A nearby
  // return leg across a divider cannot shorten the unverified tail.
  double arc=0,best=INFINITY,progress=0;
  for(size_t i=1;i<v.route.path.size() && arc<travelled;++i) {
    const Vec a=v.route.path[i-1],edge=v.route.path[i]-a;
    const double len=edge.norm();
    if(len<1e-9)continue;
    const Vec axis=edge/len;
    const double u=std::clamp((s.points.back()-a).dot(axis),0.,std::min(travelled-arc,len));
    const double gap=(s.points.back()-a-u*axis).norm();
    if(gap<best) {best=gap;progress=arc+u;}
    arc+=len;
  }
  v.tail_length=best+std::max(0.,v.route.length-progress);
  if(j.config.variant!="standard")
    return v.route.length/8+(j.config.variant=="A"?risk:0.);
  return (travelled+v.tail_length)/8 + (duration(s)+v.tail_length/j.config.car.max_vel)/6 +
         risk/3 + jerk/1000 +
         (j.previous!=0 && v.route.branch!=j.previous?.15:0.);
}
}  // namespace

bool verify(const Spline& s,double start,Occupancy& field,Model model,double now,double hold,double delay) {
  if(s.points.size()<4 || s.knots.size()!=s.points.size()+4 || !(delay>=0))return false;
  // Check every nonzero support, including the remainder of the current
  // span. Only the elapsed past is removed, never a future unsupported tail.
  for(size_t i=3;i<s.points.size();++i) {
    const double a=start+s.knots[i]-s.knots[3],b=start+s.knots[i+1]-s.knots[3];
    if(a==b || b<now)continue;
    if(!field.remaining({s.points.begin()+i-3,s.points.begin()+i+1},std::max(a,now),b+delay,model))return false;
  }
  const double last=start+duration(s);
  return last+hold>=now && field.remaining({s.points.back()},std::max(now,last),last+hold+delay,model);
}

bool brakingSweep(Motion state,double now,const Config& config,Occupancy& field,double guard) {
  if(!(state.time<=now && config.brake>0 && config.grid>0))return false;
  if(state.speed<0) {
    state.yaw+=M_PI;
    state.speed=-state.speed;
    state.steering=-state.steering;
  }
  // Avoid testing past positions against future arrivals. The tangent
  // hull covers each full bicycle arc, including the steering unwind
  // during braking. Keep the command delay and the standstill dwell.
  TimedSearch model(config.car,config.grid,[&](const auto& q,double a,double b) {
    return b<now || field.remaining(q,std::max(now,a),b,C3);
  });
  auto step=[&](double speed,double steering,double dt) {
    Motion next;
    if(!model.advance(state,speed,steering,dt,next)) {
      if(field.reason.empty())field.reason="braking-state";
      return false;
    }
    state=next;
    return true;
  };
  const double command=.01;
  if(!(guard>=0) || !std::isfinite(guard))return false;
  if(guard>0) {
    double dt=now-state.time+guard;
    const double upper=std::min(config.car.max_vel,state.speed+dt*config.car.max_acc);
    // Once the speed limit is reached, cruise for the remaining guard.
    // A single ramp over the whole interval underestimates travel.
    const double ramp=(config.car.max_vel-state.speed)/config.car.max_acc;
    if(ramp>0 && ramp<dt) {
      if(!step(config.car.max_vel,state.steering,ramp))return false;
      dt-=ramp;
    }
    if(!step(upper,state.steering,dt))return false;
  }
  if(!step(state.speed,state.steering,std::max(0.,now-state.time)+config.reaction+command))return false;
  while(state.speed>1e-9) {
    double dt=std::min(state.steering==0?config.grid:command,state.speed/config.brake);
    const double delta=config.car.steering_rate*dt;
    if(!step(std::max(0.,state.speed-dt*config.brake),
             state.steering-std::clamp(state.steering,-delta,delta),dt))return false;
  }
  return field.remaining({state.p},state.time,state.time+config.hold,C3);
}

bool handoverReserve(const Profile& profile,const Config& c,Occupancy& field) {
  if(profile.size()<2)return false;
  const auto& start=profile.front();
  if(c.variant!="standard" || c.strategy==1 || start.speed<=1e-9)return true;
  const bool short_stop=profile.back().time-start.time<=c.reaction+1e-8;
  if(!short_stop && std::none_of(field.scene.tracks.begin(),field.scene.tracks.end(),
                                 [](const Track& track){return track.moving;}))return true;
  // Deceleration in the smoothed spline can lag the search rollout.
  // Use the same sampled reference as the controller, including the
  // first monitor tick and the first search step on longer segments.
  if(!brakingSweep(start,start.time,c,field))return false;
  const auto covered=[&](double dt) {
    const auto state=forecast(start,start.time+dt,profile,c.car);
    return brakingSweep(state,state.time,c,field);
  };
  return covered(Config::monitor_period) && (short_stop || covered(c.grid));
}

Result plan(const Job& job) {
  Result out;
  const auto& c=job.config;
  const double begin=job.start.time;
  if(!job.scene || job.routes.empty()) {out.reason="no-route";return out;}
  Occupancy field(*job.scene,c.bounds);
  const bool moving=std::any_of(job.scene->tracks.begin(),job.scene->tracks.end(),
                                [](const Track& t){return t.moving;});
  const bool baseline=c.variant!="standard";
  const Model model=baseline?C0:c.model;
  // Prediction and A get one fixed-time static proposal per EGVG branch.
  // Only score() changes the near-obstacle cost between the two groups.
  const int strategy=baseline?3:c.strategy;
  const int branches=std::clamp(c.max_routes,0,int(job.routes.size()));
  const int count=baseline?1:c.max_windows;
  const double dt=c.grid;
  const double available=job.scene->stamp+c.bounds.horizon-begin-c.hold-dt-c.bounds.timing;
  auto order=schedule(strategy,branches,count);
  out.unexplored=order.size();
  std::vector<std::vector<Profile>> choices(branches);
  auto over=[&](){return Clock::now()>=job.deadline;};
  for(auto [r,k]:order) {
    if(over())break;
    --out.unexplored;
    const auto& route=job.routes[r];
    if(route.path.size()<2)continue;
    if(k==0) {
      // Window generation has one common occupancy model for all C0..C3
      // groups. Each proposal carries its actual continuous speed profile.
      TimedSearch search(c.car,c.grid,[&](const auto& q,double a,double b) {
        return !over() && field.check(q,a,b,C0);
      });
      auto guide=route.path;
      double turn_speed=c.car.max_vel;
      if(!baseline) {
        const double lookahead=c.age+c.control_timeout+c.reaction+c.hold+c.grid;
        if(!route.turn)
          guide=oncomingGuide(*job.scene,route.path,route.user_goal.value_or(route.path.back()),
                              c.bounds,lookahead);
        const bool turn_guide=!guide.empty();
        if(!turn_guide)guide=rolloutGuide(*job.scene,route.path,c.bounds.ego+c.bounds.extra);
        const Vec forward(std::cos(job.start.yaw),std::sin(job.start.yaw));
        const bool sharp=route.path.size()==2 && !route.user_goal &&
                         (route.path.back()-job.start.p).dot(forward)<std::sqrt(.5)*route.length;
        if(turn_guide || sharp)turn_speed=search.entrySpeed(job.start,guide);
        if(strategy!=1 && !turn_guide && !sharp)
          turn_speed=sideApproachSpeed(*job.scene,route,c,c.car.max_vel*lookahead);
        if(strategy!=1 && losingSightAtBend(*job.scene,route.path,c.bounds,c.car.max_vel*lookahead,c.reaction)) {
          // Limit viewpoint drift to the larger of a grid cell and the
          // position uncertainty while collecting new observations.
          const double drift=std::max(job.scene->grid.resolution,c.bounds.ep);
          turn_speed=std::min(turn_speed,drift/(c.control_timeout+c.reaction+c.hold));
        }
      }
      auto safeStop=[&](const Spline& seed) {
        return observationStop(field,c,route,seed,begin) && verify(seed,begin,field,C3,begin,c.hold);
      };
      auto propagate=[&](double delay,double cap)->Profile {
        // Shorten only the local goal, retaining the complete braking tail.
        size_t last_count=0;
        for(double h=std::min(available,4.4);h>=2*dt+delay-1e-6;h-=(h>.85?.4:dt)) {
          if(over())return {};
          // follow() already shortens a near-goal rollout to the earliest
          // reachable stop. Longer horizons repeat it for this delay and cap.
          // Retry the exact stop horizon as it may avoid speed bisection.
          if(last_count && h>=last_count*dt)continue;
          auto states=search.follow(job.start,guide,cap,delay,h,dt,c.brake);
          if(states.empty())continue;
          last_count=states.size();
          if(!progress(states,route))continue;
          auto seed=seedSpline(states,c,route.path.back());
          if(seed.points.size()==4 && job.start.speed>0) {
            // Reduce only the intermediate speed. Regenerate the timed
            // rollout so the search and the transmitted spline agree.
            for(int retry=0;retry<4 && !over() && !rollingReserve(seed,job.start,c,field);++retry) {
              const double slower=.5*states[1].speed;
              auto trial=search.follow(job.start,guide,slower,delay,2*dt,dt,c.brake);
              if(trial.size()!=3 || trial[1].speed>=states[1].speed ||
                 !progress(trial,route))break;
              auto curve=seedSpline(trial,c,route.path.back());
              if(curve.points.size()!=4)break;
              states=std::move(trial);
              seed=std::move(curve);
            }
            if(over() || !rollingReserve(seed,job.start,c,field))continue;
          }
          double end=begin+duration(seed);
          if(!field.check({seed.points.back()},end,end+c.hold,C0))continue;
          if(!baseline && strategy!=1) {
            if(!safeStop(seed))continue;
            // A successful outgoing prefix can be revoked on the next
            // control update. Reserve the entire reaction and stopping
            // distance at that update, including measured command delay.
            if(duration(seed)>c.reaction+1e-8 &&
               !brakingSweep(states[1],states[1].time,c,field))continue;
          }
          return states;
        }
        if(!baseline && strategy!=1 && delay==0 && !over() && job.start.speed==0 &&
           job.start.steering==0 && available>=dt) {
          // Last reachable window is a single grid interval. The cubic
          // has zero velocity at both ends and |a| <= brake throughout.
          auto last=job.start;
          last.time+=dt;
          double length=std::min({c.brake*dt*dt/6,cap*dt/1.5,route.length});
          last.p+=length*Vec(cos(last.yaw),sin(last.yaw));
          Profile micro{job.start,last};
          const auto seed=seedSpline(micro,c,route.path.back());
          if(progress(micro,route) && safeStop(seed))return micro;
        }
        return {};
      };
      auto pass=[&](const Motion& a,const Motion& b) {
        return baseline || field.check({a.p,b.p},a.time,b.time,C3);
      };
      // With no moving tracks, waiting only grows the unknown region.
      // Retain delays when the vehicle can unwind steering at rest.
      const double max_delay=moving || job.start.steering!=0 ? std::min(2.,available) : 0.;
      double held=begin;
      auto extend_wait=[&]() {
        if(over() || !field.check({job.start.p},held,held+dt,C3))return false;
        held+=dt;  // Same absolute times as successive TimedSearch steps.
        return true;
      };
      choices[r]=windows(strategy!=1 && !baseline,job.start.speed,c.car.max_vel,count,dt,
                         max_delay,propagate,pass,turn_speed,extend_wait);

      if(choices[r].empty()) {
        out.reason=field.reason.empty()?"no-window":field.reason;
        out.blocker=field.blocker;
      }
    }
    if(k>=int(choices[r].size()) || over())continue;
    ++out.attempted;
    out.candidates.emplace_back();
    Candidate& candidate=out.candidates.back();
    candidate.route=route;
    candidate.seed_profile=std::move(choices[r][k]);
    bool constructed=false;
    auto rebuild=[&](const Spline& s,std::vector<Cell>& cells){
      bool valid=corridor(s,begin,field,model,cells);
      if(valid && model!=C0 && !constructed){++out.constructed;constructed=true;}
      return valid;
    };
    auto optimized=optimize(seedSpline(candidate.seed_profile,c,route.path.back()),c.car,job.start.yaw,rebuild,
                             !baseline && strategy!=1 && c.retime,job.deadline);
    if(!optimized.ok) {
      out.reason=candidate.reason=optimized.reason=="corridor" && !field.reason.empty()?field.reason:optimized.reason;
      out.blocker=field.blocker;
      continue;
    }
    ++out.precheck;
    auto& s=candidate.spline;
    s=std::move(optimized.spline);
    candidate.profile=sampleSpline(s,begin,c.car.wheel_base);
    if(candidate.profile.size()<2) {
      out.reason=candidate.reason="invalid-samples";
      continue;
    }
    if(!progress(candidate.profile,route)) {
      out.reason=candidate.reason="no-progress";
      continue;
    }
    auto feasible=[&](double delay) {
      return !over() && field.check({job.start.p},begin,begin+delay,C3) &&
             observationStop(field,c,route,s,begin,delay) &&
             verify(s,begin,field,C3,begin,c.hold,delay) &&
             (model==C3 || verify(s,begin,field,model,begin,c.hold,delay));
    };
    if(!feasible(0) || !handoverReserve(candidate.profile,c,field)) {
      out.reason=candidate.reason=field.reason;
      out.blocker=field.blocker;
      continue;
    }
    ++out.postcheck;
    candidate.accepted=true;
    candidate.yield=(k>0 && moving) || (candidate.profile[1].speed<1e-8 && job.start.speed==0);
    double margin=0;
    if(job.start.speed==0 && !baseline && c.margin_weight>0)
      margin=slack(job.scene->stamp+c.bounds.horizon-begin-duration(s)-c.hold,feasible);
    candidate.rank={score(candidate,job),margin,route.branch};
    if(out.winner<0 || prefer(candidate.rank,out.candidates[out.winner].rank,job.previous,c.margin_weight))
      out.winner=int(out.candidates.size())-1;
  }
  out.fallback=field.degraded;
  if(out.winner>=0){out.reason.clear();out.blocker=-1;}
  else {
    if(!field.reason.empty())out.recordConflict(field);
    if(over()) {out.timeout=true;out.reason="worker-deadline";}
  }
  return out;
}

bool commit(const Job& job,Result& out,const Scene& latest,uint64_t epoch,double now,double elapsed) {
  Occupancy check(latest,job.config.bounds);
  return commit(job,out,check,epoch,now,elapsed);
}

bool commit(const Job& job,Result& out,Occupancy& check,uint64_t epoch,double now,double elapsed) {
  const auto& latest=check.scene;
  auto reject=[&](std::string reason){out.reason=std::move(reason);return false;};
  if(!(elapsed>=0 && elapsed<=job.config.budget)) {
    out.timeout=true;return reject("deadline");
  }
  if(epoch!=job.epoch || !(job.start.time>now) || !job.scene || latest.version<job.scene->version ||
     !(latest.stamp<=now && now-latest.stamp<=job.config.age))return reject("stale");
  if(out.winner<0 || out.winner>=int(out.candidates.size()))return false;
  const auto& v=out.candidates[out.winner];
  if(!v.accepted)return false;
  const auto& c=job.config;
  // A field reused by the execution thread must enforce this job's
  // entire prediction and footprint model, even on the same snapshot.
  const auto limits=[](const Limits& b) {
    return std::tie(b.ep,b.ev,b.speed,b.accel,b.horizon,b.ego,b.extra,b.hidden_speed,
                    b.hidden_radius,b.timing,b.hidden_min_radius);
  };
  if(limits(check.bounds)!=limits(c.bounds))return reject("incompatible-bounds");
  if(!observationStop(check,c,v.route,v.spline,job.start.time) ||
     !verify(v.spline,job.start.time,check,C3,job.start.time,c.hold) ||
     !handoverReserve(v.profile,c,check) ||
     (c.variant=="standard" && c.model!=C3 &&
      !verify(v.spline,job.start.time,check,c.model,job.start.time,c.hold))) {
    out.recordConflict(check);
    return reject(check.reason);
  }
  if(!check.degraded.empty())out.fallback=check.degraded;
  return true;
}

std::string stopAction(bool covered,bool stopped,bool fault) {
  if(!covered || fault)return "FAULT";
  return stopped?"HOLD":"BRAKE";
}
}  // namespace tgh
