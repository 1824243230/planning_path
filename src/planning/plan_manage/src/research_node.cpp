#include "plan_manage/research_planner.h"
#include "plan_manage/execution.h"
#include "plan_manage/odometry_inbox.h"
#include "plan_manage/trajectory_handover.h"
#include "plan_env/sdf_map.h"
#include <json/json.h>
#include <std_msgs/Int64.h>
#include <std_msgs/String.h>
#include <nav_msgs/Path.h>
#include <future>
#include <optional>

namespace tgh {
namespace {
using Clock=std::chrono::steady_clock;
double ms(Deadline start) {return std::chrono::duration<double,std::milli>(Clock::now()-start).count();}
double now() {return ros::Time::now().toSec();}
Config config(const ros::NodeHandle& nh) {
  ros::NodeHandle p(nh,"research");
  auto number=[&](const char* key){return p.param(key,0.);};
  Config c;
  c.strategy=p.param<std::string>("strategy","P3")[1]-'0';
  c.model=Model(p.param<std::string>("corridor","C3")[1]-'0');
  c.variant=p.param<std::string>("variant","standard");
  c.read_only=p.param("read_only",false);
  c.retime=p.param("time_optimization",true);
  c.max_routes=p.param("max_routes",3);
  c.max_windows=p.param("max_windows",3);
  c.budget=number("budget_ms"); c.reserve=number("reserve_ms");
  c.margin_weight=number("margin_weight"); c.grid=number("grid_s");
  c.brake=number("brake_decel");c.hold=number("hold_s");c.reaction=number("reaction_s");
  c.control_timeout=number("control_timeout_s");
  c.age=number("max_age_s");c.odom_age=number("odom_timeout_s");
  c.car={number("wheel_base"),number("steering_deg")*M_PI/180,number("max_vel"),
         number("max_acc"),number("ddelta_max")};
  c.bounds={number("position_error"),number("velocity_error"),number("obstacle_speed"),
            number("obstacle_accel"),number("horizon_s"),number("body_radius"),
            number("tracking_error"),number("hidden_speed"),number("hidden_radius"),number("timing_error")};
  c.bounds.hidden_min_radius=number("hidden_min_radius");
  return c;
}

struct Round {Job job;Deadline began;std::future<Result> result;bool expired=false;};

class Research {
 public:
  explicit Research(ros::NodeHandle& nh):cfg(config(nh)),map(nh),odom(nh),
      confirmation(nh.param("research/confirmation",3)) {
    map.initMap();
    decision=nh.advertise<std_msgs::String>("/tgh_research/decision",10);
    if(!cfg.read_only) {
      invalidate=nh.advertise<std_msgs::Int64>("/tgh_research/invalidate_through",5,true);
      spline=nh.advertise<plan_manage::Bspline>("/planning/bspline",5);
      guide=nh.advertise<nav_msgs::Path>("/TopoPlan/guide_path",5);
    }
    goal_sub=nh.subscribe("/waypoint_generator/waypoints",1,&Research::waypoint,this);
    timer=nh.createWallTimer(ros::WallDuration(.005),&Research::tick,this);
  }
 private:
  Config cfg;
  ExecutionChecks checks{cfg.bounds};
  SDFMap map;
  OdometryInbox odom;
  const int confirmation;
  int clearance_needed=0;
  uint64_t clearance_version=0;
  ros::Subscriber goal_sub;
  ros::Publisher decision,invalidate,spline,guide;
  ros::WallTimer timer;
  std::optional<Vec> goal;
  std::optional<Route> previous;
  std::optional<Execution> active,pending;
  std::optional<Round> round;
  Motion car{Vec::Zero()};
  double tick_gap_ms=0,tick_queue_wall_ms=0;
  uint64_t epoch=0,checked_version=0;
  int64_t id=0;
  double clock=0,next_check=0,next_plan=0;
  int stopped=0;
  uint64_t planned_version=0;
  bool braking=false;
  double brake_by=0;
  double short_stop_until=0;

  void revoke() {
    ++epoch;
    short_stop_until=0;
    if(active || pending) {
      braking=true;stopped=0;
      if(brake_by==0)brake_by=now()+cfg.reaction;
    }
    if((active || pending) && !cfg.read_only) {
      std_msgs::Int64 msg;
      msg.data=id;
      invalidate.publish(msg);
    }
    active.reset();pending.reset();
  }
  void waypoint(const nav_msgs::PathConstPtr& msg) {
    if(msg->poses.empty())return;
    const auto& p=msg->poses[0].pose.position;
    if(!std::isfinite(p.x) || !std::isfinite(p.y) || p.z<-.1)return;
    revoke();previous.reset();goal=Vec(p.x,p.y);next_plan=0;planned_version=0;
  }
  bool applyOdometry(const nav_msgs::OdometryConstPtr& msg) {
    double t=msg->header.stamp.toSec();
    const auto& p=msg->pose.pose;
    const auto& twist=msg->twist.twist;
    // Match the research controller before TF normalizes the input.
    const auto& q=p.orientation;
    const double norm=std::sqrt(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w);
    if(!(std::abs(norm-1.)<=1e-3))return false;
    auto yaw=tf::getYaw(p.orientation);
    double v=twist.linear.x*cos(yaw)+twist.linear.y*sin(yaw);
    if(!std::isfinite(v) || !std::isfinite(yaw) ||
       !std::isfinite(twist.angular.z) || !std::isfinite(p.position.x) || !std::isfinite(p.position.y))return false;
    if(!odom.fresh(msg->header.stamp,cfg.odom_age))stopped=0;
    stopped=std::abs(v)<=.02?std::min(3,stopped+1):0;
    double steer=std::abs(v)>.02?std::atan(cfg.car.wheel_base*twist.angular.z/v):0;
    car={{p.position.x,p.position.y},yaw,stopped==3?0:v,steer,t};
    return true;
  }
  bool fresh(double t) const {return odom.fresh(ros::Time(t),cfg.odom_age);}
  Motion ahead(double time) const {
    static const Profile empty;
    return forecast(car,time,active?active->profile:empty,cfg.car);
  }

  struct StopFailure {
    std::string reason;
    int blocker=-1;
    Vec cell=Vec::Zero();
  };
  void report(const Snapshot& scene,std::string action,const Result& r,double elapsed=0,
              const StopFailure* stop=nullptr) {
    Json::Value data;
    data["stamp"]=now();data["observation_stamp"]=scene?scene->stamp:0.;
    data["odom_stamp"]=odom.stamp().toSec();
    data["odom_receipt_stamp"]=odom.receipt().toSec();
    data["tick_stamp"]=clock;
    data["tick_gap_ms"]=tick_gap_ms;
    data["tick_queue_wall_ms"]=tick_queue_wall_ms;
    data["committed"]=r.committed;
    if(stop) {
      data["stop_reason"]=stop->reason;
      data["stop_blocker"]=stop->blocker;
      data["stop_x"]=stop->cell.x();data["stop_y"]=stop->cell.y();
    }
    data["snapshot"]=Json::UInt64(scene?scene->version:0);data["action"]=action;
    data["trajectory_id"]=Json::Int64(id);data["plan_ms"]=elapsed;
    data["model"]=cfg.variant=="standard"?"C"+std::to_string(cfg.model):cfg.variant;
    data["fallback"]=r.fallback;data["reason"]=r.reason;
    data["branch"]=previous?previous->branch:0;data["blocker"]=r.blocker;
    data["conflict_time"]=r.conflict_time;
    data["conflict_x"]=r.cell.x();data["conflict_y"]=r.cell.y();
    data["attempted"]=r.attempted;data["constructed"]=r.constructed;
    data["precheck"]=r.precheck;data["postcheck"]=r.postcheck;
    data["unexplored"]=r.unexplored;data["timeout"]=r.timeout;
    data["tracks"]=Json::arrayValue;data["candidates"]=Json::arrayValue;
    if(scene)for(const auto& tr:scene->tracks) {
      Json::Value row;
      row["id"]=tr.id;row["x"]=tr.p.x();row["y"]=tr.p.y();row["vx"]=tr.v.x();row["vy"]=tr.v.y();
      row["stamp"]=tr.stamp;row["sigma"]=tr.sigma;row["radius"]=tr.radius;row["trusted"]=tr.trusted;
      row["moving"]=tr.moving;
      row["valid_until"]=tr.stamp+cfg.bounds.horizon;
      data["tracks"].append(row);
    }
    for(const auto& c:r.candidates) {
      Json::Value row;
      row["branch"]=c.route.branch;row["accepted"]=c.accepted;row["reason"]=c.reason;
      row["margin"]=c.rank.margin;row["cost"]=c.rank.cost;
      row["tail_length_m"]=c.tail_length;
      row["route"]=Json::arrayValue;
      for(const Vec& p:c.route.path) {
        Json::Value point(Json::arrayValue);
        point.append(p.x());point.append(p.y());
        row["route"].append(point);
      }
      row["seed_profile"]=Json::arrayValue;
      for(const auto& state:c.seed_profile) {
        Json::Value sample(Json::arrayValue);
        for(double x:{state.time,state.p.x(),state.p.y(),state.yaw,state.speed,state.steering})
          sample.append(x);
        row["seed_profile"].append(sample);
      }
      row["path"]=Json::arrayValue;
      for(const auto& state:c.profile) {
        Json::Value sample(Json::arrayValue);
        for(double x:{state.time,state.p.x(),state.p.y(),state.yaw})sample.append(x);
        row["path"].append(sample);
      }
      data["candidates"].append(row);
    }
    std_msgs::String msg;
    msg.data=Json::FastWriter().write(data);
    decision.publish(msg);
  }
  struct Submission {
    std::optional<Route> route;
    std::optional<Execution> execution;
    plan_manage::Bspline message;
    nav_msgs::Path path;
  };
  void prepare(Submission& next,const Job& j,const Candidate& v) const {
    next.route=v.route;
    if(cfg.read_only)return;
    const auto& s=v.spline;
    auto& msg=next.message;
    msg.traj_id=id+1;msg.start_time.fromSec(j.start.time);msg.order=3;
    msg.yaw_pts=s.yaw;msg.knots=s.knots;
    msg.yaw_dt=(s.knots[s.points.size()]-s.knots[3])/(s.yaw.size()-3);
    msg.pos_pts.reserve(s.points.size());
    for(const Vec& q:s.points) {
      geometry_msgs::Point p;
      p.x=q.x();p.y=q.y();msg.pos_pts.push_back(p);
    }
    next.execution=Execution::fromCandidate(v,j.start.time,msg.traj_id);
    auto& path=next.path;
    path.header.stamp=ros::Time::now();path.header.frame_id="world";
    path.poses.reserve(v.route.path.size());
    for(const auto& q:v.route.path) {
      geometry_msgs::PoseStamped p;
      p.header=path.header;p.pose.orientation.w=1;
      p.pose.position.x=q.x();p.pose.position.y=q.y();
      path.poses.push_back(p);
    }
  }
  void publish(Submission& next) {
    previous.swap(next.route);
    if(cfg.read_only)return;
    pending.swap(next.execution);
    // A short, certified stop has little overlap with the next scan.
    // Retain this hint for one grid interval beyond natural expiry only.
    const double duration=pending->spline.knots[pending->spline.points.size()]-
                          pending->spline.knots[3];
    short_stop_until=duration<=cfg.reaction+cfg.grid+1e-8 ?
                     pending->start+duration+cfg.grid : 0.;
    id=next.message.traj_id;
    spline.publish(next.message);
    guide.publish(next.path);
  }
  bool stopCovered(const Snapshot& scene,double time,StopFailure& failure,double guard=0) {
    if(!scene || !fresh(time)) {
      failure.reason=scene?"stale-odometry":"stale-scene";
      return false;
    }
    auto& field=checks.begin(scene);
    auto contingency=cfg;
    // Revocation starts one reaction timer. Consecutive braking checks
    // cannot start that same delay again.
    if(brake_by>0)contingency.reaction=std::clamp(brake_by-time,0.,cfg.reaction);
    if(brakingSweep(car,time,contingency,field,guard))return true;
    failure={field.reason,field.blocker,field.conflict_cell};
    if(stopped==3 && !active && !pending) {
      clearance_needed=confirmation;
      clearance_version=scene->version;
    }
    return false;
  }

  // A near obstacle can briefly vanish inside the lidar blind zone. After
  // a failed standstill sweep, require distinct, consecutive covered scans
  // before either restarting or declaring arrival. A new goal is no evidence.
  bool clearanceConfirmed(const Snapshot& scene,double time) {
    if(!clearance_needed)return true;
    if(clearance_version==scene->version)return false;
    if(scene->version!=clearance_version+1 || stopped!=3)clearance_needed=confirmation;
    clearance_version=scene->version;
    StopFailure failure;
    Result out;
    if(!stopCovered(scene,time,failure)) {
      out.reason="UNVERIFIED_STOP recheck";
      report(scene,"FAULT",out,0,&failure);
      return false;
    }
    if(stopped==3 && --clearance_needed==0)return true;
    out.reason="confirming-clearance";
    report(scene,stopped==3?"HOLD":"BRAKE",out);
    return false;
  }
  void blocked(const Snapshot& scene,Result& out,double elapsed=0) {
    StopFailure failure;
    if(active || pending) {
      monitor(scene,now());
      if(active || pending) {
        // No replacement is ready. A tracking command can keep
        // accelerating until the next monitor callback. If that would
        // spend the braking reserve, revoke now, then check the actual
        // immediate brake separately. Short rest-to-rest stops are
        // already committed to zero speed within one reaction interval.
        const double guard=active && active->end(cfg.control_timeout)-active->start>cfg.reaction+1e-8
                           ?Config::monitor_period+cfg.bounds.timing:0.;
        if(stopCovered(scene,now(),failure,guard)){
          report(scene,active?"TRACK":stopAction(true,stopped==3,false),out,elapsed);
          return;
        }
        revoke();
      } else return;
    }
    const bool safe=stopCovered(scene,now(),failure);
    if(!safe)out.reason="UNVERIFIED_STOP "+out.reason;
    if(safe && !cfg.read_only && goal && stopped==3 && out.reason=="no-window" &&
       (*goal-car.p).dot(Vec(std::cos(car.yaw),std::sin(car.yaw)))<0)
      ROS_WARN_THROTTLE(5., "Goal behind vehicle. Holding until a safe forward turn is available.");
    report(scene,stopAction(safe,stopped==3,!safe),out,elapsed,safe?nullptr:&failure);
  }
  void monitor(const Snapshot& scene,double time) {
    const auto ended=advanceExecution(active,pending,time,cfg.control_timeout,brake_by);
    if(ended && !cfg.read_only) {
      std_msgs::Int64 msg;
      msg.data=ended;
      invalidate.publish(msg);
    }
    if(!scene || !fresh(time)) {
      if(active || pending)revoke();
      // Once the measured state or observation is stale, no stopping
      // envelope can be certified. Recovery must not erase this failure.
      StopFailure failure;
      failure.reason=scene?"stale-odometry":"stale-scene";
      Result out;
      out.reason="UNVERIFIED_STOP "+failure.reason;
      report(scene,"FAULT",out,0,&failure);return;
    }
    if(ended && !pending) {
      // Natural expiry leaves the goal and any in-flight proposal intact.
      Result r;r.reason="motion-ended";blocked(scene,r);return;
    }
    if(!pending && !active)return;
    auto& field=checks.begin(scene);
    monitorExecution(active,pending,field,time,cfg,[&](Result& conflict) {
      revoke();
      blocked(scene,conflict);
    });
  }

  using Raw=std::vector<std::vector<Eigen::Vector3d>>;
  Raw topology(Vec start,Vec end,double yaw,Deadline deadline) {
    if(!map.isInMap2D(start) || !map.isInMap2D(end))return {};
    if(!map.trialRoutes({start.x(),start.y(),0},{end.x(),end.y(),0},yaw,deadline))return {};
    return map.getVoroPaths(0);
  }
  void launch(const Snapshot& scene,double time) {
    Round item;
    item.began=Clock::now();
    auto& j=item.job;
    j.epoch=epoch;j.scene=scene;j.config=cfg;
    // Choose the handover BEFORE predicting the state and solving. When
    // rolling through a short visibility window, reserve half a grid step
    // for a fresh-scan solve. Keep both the command and timing margins.
    // A missed handover cannot be retimed or accepted on a later tick.
    double lead=cfg.budget*.001;
    if(cfg.variant=="standard" && cfg.strategy!=1 && time<short_stop_until &&
       time-scene->stamp<=.5*cfg.grid && std::abs(car.speed)<=cfg.brake*cfg.reaction)
      lead=std::min(lead,std::max(.5*cfg.grid,cfg.reserve*.001));
    j.start=ahead(time+lead+cfg.bounds.timing+.01);
    j.previous=previous?previous->branch:0;
    j.deadline=item.began+std::chrono::microseconds(long((cfg.budget-cfg.reserve)*1000));
    const Vec a=j.start.p,b=*goal;
    Raw raw=topology(a,b,j.start.yaw,j.deadline);
    auto select=[&](){return routes(*scene,a,j.start.yaw,b,raw,previous?&*previous:nullptr,cfg.max_routes);};
    j.routes=select();
    if(j.routes.size()<=1 && (cfg.strategy==3 || cfg.variant!="standard") && cfg.max_routes>1) {
      for(Vec gate:alternateGates(*scene,a,b)) {
        if(Clock::now()>=j.deadline)break;
        auto left=topology(a,gate,j.start.yaw,j.deadline);
        auto right=topology(gate,b,std::atan2(gate.y()-a.y(),gate.x()-a.x()),j.deadline);
        if(left.empty() || right.empty())continue;
        auto path=std::move(left.front());
        path.insert(path.end(),right.front().begin(),right.front().end());
        raw.push_back(std::move(path));
      }
      j.routes=select();
    }
    if(j.routes.empty() && Clock::now()<j.deadline) {
      // A blocked goal need not keep the scanner at the start. Ask the
      // same topology planner for an observed, stoppable prefix. Retain
      // the user's goal and include the unverified tail in route length.
      const auto& l=cfg.bounds;
      const double reserve=l.ego+l.extra+l.ep+l.speed*(cfg.age+cfg.reaction+cfg.hold+l.timing);
      if(auto view=observationGoal(*scene,a,b,reserve)) {
        auto prefix=topology(a,*view,j.start.yaw,j.deadline);
        j.routes=routes(*scene,a,j.start.yaw,*view,prefix,
                        previous?&*previous:nullptr,cfg.max_routes,b);
        for(auto& route:j.routes)route.length+=(b-*view).norm();
      }
    }
    if(cfg.variant=="standard" && Clock::now()<j.deadline)
      for(auto& route:j.routes)
        guideTurn(*scene,route,j.start.yaw,cfg.car.radius(),cfg.bounds.ego+cfg.bounds.extra,
                  previous && previous->branch==route.branch ? previous->turn : 0);
    item.result=std::async(std::launch::async,plan,j);
    round.emplace(std::move(item));
  }
  void finish(const Snapshot& latest) {
    auto& item=*round;
    auto& j=item.job;
    Result out;
    try {out=item.result.get();}
    catch(const std::exception& e) {out.reason=e.what();}
    if(!goal || j.epoch!=epoch) {round.reset();return;}
    const double t=now();
    bool ok=latest && fresh(t) && commit(j,out,checks.begin(latest),epoch,t,ms(item.began));
    if(ok) {
      auto a=ahead(j.start.time);
      auto& field=checks.begin(latest);
      ok=(a.p-j.start.p).norm()<=cfg.bounds.extra &&
         std::abs(std::remainder(a.yaw-j.start.yaw,2*M_PI))<=.25 && std::abs(a.speed-j.start.speed)<=.4 &&
         field.remaining({car.p,a.p,j.start.p},t,j.start.time,C3);
      if(!ok) {
        out.reason="handover";
        out.recordConflict(field);
      }
    }
    Submission next;
    const Candidate* winner=ok?&out.candidates[out.winner]:nullptr;
    const bool waiting=winner && winner->profile[1].speed<1e-8 && car.speed==0;
    if(winner && !waiting)prepare(next,j,*winner);

    // The scene and odometry are frozen for this tick.
    // Time may advance while copying the execution, spline and guide path.
    if(!goal || j.epoch!=epoch) {round.reset();return;}
    const double at=now();
    const bool current=latest && at>=t && latest->stamp<=at && at-latest->stamp<=cfg.age;
    const double elapsed=ms(item.began);
    if(!(elapsed>=0 && elapsed<=cfg.budget && at+cfg.bounds.timing+.01<=j.start.time+1e-9)) {
      short_stop_until=0;
      out.timeout=true;out.reason="deadline";ok=false;
    } else if(!current || !fresh(at)) {
      out.reason=current?"stale-odometry":"stale-scene";ok=false;
    }
    if(ok) {
      const Candidate& v=*winner;
      if(waiting && (active || pending))revoke();
      if(!waiting) {publish(next);out.committed=!cfg.read_only;}
      const bool detour=v.route.branch!=j.routes.front().branch ||
        v.route.length>(*goal-j.start.p).norm()+2*cfg.bounds.ego;
      report(latest,waiting?"YIELD":detour?"DETOUR":v.yield?"YIELD":"TRACK",
             out,elapsed);
    } else blocked(current?latest:Snapshot{},out,elapsed);
    round.reset();
  }

  void tick(const ros::WallTimerEvent& event) {
    const double time=odom.poll([this](const auto& msg){return applyOdometry(msg);}).toSec();
    tick_gap_ms=clock>0 ? 1000*std::max(0.,time-clock) : 0.;
    tick_queue_wall_ms=1000*(event.current_real-event.current_expired).toSec();
    if(time<clock) {
      revoke();map.resetResearch();goal.reset();previous.reset();stopped=0;car.time=0;
      clearance_needed=0;
      next_check=next_plan=0;
    }
    clock=time;
    if(!goal && !round)return;
    auto scene=map.snapshot(time,cfg.age);
    if(clearance_needed && (!scene || !fresh(time)))clearance_needed=confirmation;
    if(goal && (time>=next_check || (scene && scene->version!=checked_version))) {
      next_check=time+Config::monitor_period;checked_version=scene?scene->version:0;
      monitor(scene,time);
    }
    if(goal && fresh(time) && !cfg.read_only) {
      // The new reference starts in the future. Do not launch a new
      // forward primitive through a goal within the measured stopping range.
      const double distance=(*goal-car.p).norm();
      const double stop=car.speed*car.speed/(2*cfg.brake)+.03*std::abs(car.speed);
      if(distance<.12+stop && !braking && (active || pending)) {
        revoke();Result out;out.reason="goal-brake";blocked(scene,out);
      }
      if(braking && stopped>=3)braking=false;
    }
    if(round) {
      const bool ready=round->result.wait_for(std::chrono::milliseconds(0))==std::future_status::ready;
      if(ready) {
        if(round->expired)round.reset();
        else finish(scene);
      } else if(ms(round->began)>cfg.budget) {
        // Destroying an unfinished std::async future can block the ROS
        // callback. Invalidate the result now and drain it only when ready.
        // Never spawn another worker while the old worker still owns CPU.
        const bool first=!round->expired;
        round->expired=true;
        short_stop_until=0;
        if(goal && (first || time>=next_plan)) {
          next_plan=time+.05;
          Result out;out.reason="worker-deadline";out.timeout=true;
          blocked(scene,out,ms(round->began));
        }
      }
    }
    if(!scene || !goal || !fresh(time) || round || pending)return;
    if(!clearanceConfirmed(scene,time) || time<next_plan)return;
    if(braking) {
      next_plan=time+.05;
      Result out;out.reason="braking";blocked(scene,out);return;
    }
    if((*goal-car.p).norm()<.2 && stopped==3) {
      // Arrival also needs a covered stop. A stationary car can lose
      // visibility or face a crossing target during the required dwell.
      revoke();
      StopFailure failure;
      if(!stopCovered(scene,time,failure)) {
        next_plan=time+.05;
        Result out;out.reason="UNVERIFIED_STOP goal";
        report(scene,"FAULT",out,0,&failure);
        return;
      }
      goal.reset();previous.reset();report(scene,"HOLD",{});return;
    }
    // Only defer a new solve. Monitoring, expiry and the independent
    // braking response above are never gated on the next frame.
    if(active && active->awaitObservation(cfg,time-scene->stamp))return;
    // Plan once on each new sensor frame. Rechecking on the 50 ms guard
    // timer is independent and never resets observation age.
    if(scene->version==planned_version && !active && !cfg.read_only)return;
    planned_version=scene->version;
    next_plan=time+(cfg.read_only?.1:.05);
    launch(scene,time);
  }
};
}  // namespace
int runResearch(ros::NodeHandle& nh) {
  Research research(nh);
  ros::spin();
  return 0;
}
}  // namespace tgh
