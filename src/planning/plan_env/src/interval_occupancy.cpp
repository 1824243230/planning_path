#include "plan_env/interval_occupancy.h"
#include <array>
#include <algorithm>

namespace tgh {
namespace {
constexpr int count=16;
const auto normals=[]{
  std::array<Vec,count> v;
  for(int i=0;i<count;++i) v[i]={cos(i*2*M_PI/count),sin(i*2*M_PI/count)};
  return v;
}();
constexpr double gap=1e-4;
constexpr int tile=4;
}

// A translating disk cannot cross a measured surface. For the normal
// pointing from the car to the portal, take the plane through a hit O.
// In coordinates centred on O, a centre at (u,v), u>0, needs a tangent
// followed by an arc to reach u=0 outside the exclusion disk. The excess
// over straight motion decreases with u and |v|. Their separate maxima
// therefore bound the entire portal, including both endpoints.
double Occupancy::detour(Run& run,int axis,double travel) {
  // The walls and normals are immutable for this snapshot. Only construct
  // the tangent/arc geometry for directions actually queried at a shadow.
  if(run.turns==SIZE_MAX) {
    run.turns=directions_.size();
    directions_.resize(run.turns+count);
  }
  auto& range=directions_[run.turns+axis];
  if(range.begin==SIZE_MAX) {
    const Vec normal=normals[axis],tangent(-normal.y(),normal.x());
    const Vec mid=.5*(run.a+run.z),extent=.5*(run.z-run.a);
    const double du=extent.dot(normal.cwiseAbs()),dv=extent.dot(tangent.cwiseAbs());
    range.begin=turns_.size();
    for(size_t k=run.wall_begin;k<run.wall_end;++k) {
      const Vec delta=mid-walls_[k].point;
      const double origin=delta.dot(normal),radius=walls_[k].radius;
      if(origin<=du)continue;
      const double u=origin+du,v=std::abs(delta.dot(tangent))+dv;
      if(v>=radius)continue;
      const double d=std::hypot(u,v);
      if(d<radius)continue;
      const double arc=std::max(0.,std::atan2(u,v)-std::acos(radius/d));
      const double penalty=std::sqrt(std::max(0.,d*d-radius*radius))+radius*arc-u;
      if(penalty>0)turns_.push_back({origin-du,radius,penalty});
    }
    range.end=turns_.size();
  }

  // Every wall bounds the SAME motion. Take the strongest lower bound,
  // never their sum. Before reaching the plane, a disk at projection x
  // can reach it after at most r*asin(x/r) extra travel along the arc.
  double excess=0;
  for(size_t k=range.begin;k<range.end;++k) {
    const auto& turn=turns_[k];
    if(turn.penalty<=excess)continue;
    const double straight=turn.origin-travel;
    const double remaining=straight+turn.penalty;
    if(remaining<=0)excess=turn.penalty;
    else {
      const double projection=turn.radius*std::sin(std::min(M_PI/2,remaining/turn.radius));
      excess=std::max(excess,projection-straight);
    }
  }
  return excess;
}

// Compress equal adjacent occupied/unknown cells. A run is an exact rectangle.
Occupancy::Occupancy(const Scene& s,Limits b): scene(s),bounds(b) {
  const Grid& g=s.grid;
  // With a live scan, even historical free cells can be occluded.
  if(!g.current_scan && std::all_of(g.cells.begin(),g.cells.end(),[](char v){return v==0;}))return;
  rows_.resize(g.ny);
  stride_=(g.nx+tile-1)/tile+1;
  tiles_.resize(stride_*((g.ny+tile-1)/tile+1));
  auto mark=[&](int y,int begin,int end) {
    auto row=tiles_.begin()+(y/tile+1)*stride_+1;
    std::fill(row+begin/tile,row+(end+tile-1)/tile,1);
  };
  // An unseen centre entering observed free space must cross a free /
  // unknown interface, not a known static wall. Every unknown cell remains
  // an obstacle, but only the interfaces can emit time-growing fronts.
  const double r=b.hidden_min_radius, h=g.resolution;
  // Only a measured wall or a beam sample can tighten a portal.
  const bool witnesses=r>0 && r<=b.hidden_radius && r<h*100 &&
      (!g.beam_samples.empty() || std::find(g.cells.begin(),g.cells.end(),1)!=g.cells.end());
  const int range=witnesses ? int(std::ceil(r/h))+1 : 0;
  // Rows without samples all read from the same initial row of -1s.
  // Initialize each remaining row once, when its first sample arrives.
  std::vector<size_t> offset(range || g.current_scan ? g.ny : 0);
  std::vector<int> observed;
  if(range || g.current_scan) {
    observed.reserve((1+std::min(size_t(g.ny),g.beam_samples.size()))*g.nx);
    observed.resize(g.nx,-1);
  }
  // A front needs an adjacent free cell. Historical queries without a
  // current scan still consider interfaces across the full map.
  int left=g.current_scan?g.nx:0, right=g.current_scan?-1:g.nx-1;
  // One empty row on either side simplifies the boundary test below.
  std::vector<char> free_rows(g.ny+2,0);
  // Link this scan's representatives within each cell, without allocating
  // separate containers for every map cell or copying the sample points.
  std::vector<int> previous(range?g.beam_samples.size():0,-1);
  if(range || g.current_scan)for(size_t k=0;k<g.beam_samples.size();++k) {
    const auto& p=g.beam_samples[k];
    if(!p.allFinite())continue;
    auto id=((p-g.origin)/h).array().floor().cast<int>().eval();
    const int state=g.at(id.x(),id.y());
    if(state<0)continue;
    if(state==0) {
      free_rows[id.y()+1]=1;
      left=std::min(left,id.x()-1);
      right=std::max(right,id.x()+1);
    }
    auto& row=offset[id.y()];
    if(!row) {
      row=observed.size();
      observed.resize(row+g.nx,-1);
    }
    int& head=observed[row+id.x()];
    if(range)previous[k]=head;
    head=int(k);
  }
  // Historical free evidence still guides topology. The executable
  // area is bounded by returns on this scan, including new occlusions.
  auto visible=[&](int x,int y) {
    int state=g.at(x,y);
    return state==0 && g.current_scan && observed[offset[y]+x]<0?-1:state;
  };
  // Projected rays can leave disconnected pockets of previously seen
  // free cells inside a divider. A hidden centre must still cross into
  // the component containing the scanner before it can emerge here.
  // RayLayers starts each scan at the sensor. Without a current ray
  // witness keep every interface, including disconnected pockets.
  std::vector<char> connected;
  if(range && !g.beam_samples.empty()) {
    auto start=((g.beam_samples.front()-g.origin)/h).array().floor().cast<int>().eval();
    if(g.at(start.x(),start.y())==0) {
      connected.assign(g.cells.size(),0);
      std::vector<int> queue{start.y()*g.nx+start.x()};
      connected[queue.front()]=1;
      for(size_t k=0;k<queue.size();++k) {
        int id=queue[k],x=id%g.nx,y=id/g.nx;
        for(int j=std::max(0,y-1);j<=std::min(g.ny-1,y+1);++j)
          for(int i=std::max(0,x-1);i<=std::min(g.nx-1,x+1);++i) {
            int next=j*g.nx+i;
            if(!connected[next] && visible(i,j)==0) {
              connected[next]=1;
              queue.push_back(next);
            }
          }
      }
    }
  }
  auto portal=[&](int x,int y,int dx,int dy) {
    if(visible(x+dx,y+dy)!=0 || (!connected.empty() && !connected[(y+dy)*g.nx+x+dx]))return;
    // All subdivisions of one edge share its local static measurements.
    const size_t wall_begin=walls_.size(),run_begin=rows_[y].size();
    constexpr int subdivisions=2;
    // A centre leaving unknown space has to cross this full common edge.
    auto section=[&](auto&& split,Vec mid,Vec extent,int depth)->void {
    double closest2=r*r,nearest=INFINITY;
    for(int j=std::max(0,y-range);range && j<=std::min(g.ny-1,y+range);++j)
      for(int i=std::max(0,x-range);i<=std::min(g.nx-1,x+range);++i) {
        const int k=observed[offset[j]+i];
        if(g.at(i,j)==1) {
          const Vec witness=k>=0?g.beam_samples[k]:g.center(i,j);
          const double core=k>=0?r:r-h*std::sqrt(.5);
          if(core>0) {
            if(((mid-witness).cwiseAbs()+extent).squaredNorm()<core*core)return;
            nearest=std::min(nearest,(mid-witness).norm()-core);
            if(depth==subdivisions)walls_.push_back({witness,core});
          }
          // No centre fits anywhere on the edge, even if the wall
          // hit was at the farthest possible corner of its voxel.
          if(((mid-g.center(i,j)).cwiseAbs()+extent+Vec::Constant(.5*h)).squaredNorm()<r*r)return;
        }
        if(k<0 || g.at(i,j)!=0)continue;
        // An undetected opaque disk did not cover a fresh free ray.
        // Reverse triangle inequality bounds distance already required
        // before crossing ANY point of this edge. Do not subtract time
        // from the disk radius, only from its possible travel.
        for(int sample=k;sample>=0;sample=previous[sample]) {
          const double d2=((mid-g.beam_samples[sample]).cwiseAbs()+extent).squaredNorm();
          closest2=std::min(closest2,d2);
        }
      }
    if(depth && nearest<2*h) {
      split(split,mid-.5*extent,.5*extent,depth-1);
      split(split,mid+.5*extent,.5*extent,depth-1);
      return;
    }
    const double approach=std::max(0.,r-std::sqrt(closest2));
    rows_[y].push_back({mid-extent,mid+extent,true,true,approach,wall_begin,walls_.size()});
    };
    section(section,g.center(x,y)+.5*h*Vec(dx,dy),.5*h*Vec(std::abs(dy),std::abs(dx)),subdivisions);
    if(rows_[y].size()==run_begin)walls_.resize(wall_begin);
  };
  for(int y=0;y<g.ny;++y) {
    // Without a fresh free cell on this row or an adjacent row, no
    // interface can emit a front. Historical free and unknown cells
    // then form one unknown run unless a wall interrupts it.
    if(g.current_scan && !free_rows[y] && !free_rows[y+1] && !free_rows[y+2]) {
      const auto row=g.cells.begin()+size_t(y)*g.nx;
      // The common wall-free case can be reduced a vector at a time.
      unsigned char wall=0;
      for(int x=0;x<g.nx;++x)wall |= (row[x]!=0 && row[x]!=char(-1));
      if(!wall) {
        mark(y,0,g.nx);
        rows_[y].push_back({g.origin+h*Vec(0,y),g.origin+h*Vec(g.nx,y+1),true,false,0});
        continue;
      }
    }
    for(int x=0;x<g.nx;) {
      const int v=visible(x,y);
      if(!v){++x;continue;}
      int begin=x;
      while(x<g.nx && visible(x,y)==v) {
        if(v<0 && x>=left && x<=right) {
          portal(x,y,1,0);portal(x,y,-1,0);portal(x,y,0,1);portal(x,y,0,-1);
        }
        ++x;
      }
      mark(y,begin,x);
      rows_[y].push_back({g.origin+h*Vec(begin,y),g.origin+h*Vec(x,y+1),v<0,false,0});
    }
  }
  for(size_t row=stride_;row<tiles_.size();row+=stride_) {
    int sum=0;
    for(int x=1;x<stride_;++x) {
      sum+=tiles_[row+x];
      tiles_[row+x]=sum+tiles_[row+x-stride_];
    }
  }
}

bool Occupancy::hasRuns(double left,double right,int first,int last) const {
  if(tiles_.empty() || first>last)return false;
  // An interface on a grid line belongs to the unknown cell on either
  // side. Include neighbouring columns even at a rounded grid boundary.
  const auto& g=scene.grid;
  const int x0=std::max(0,int(std::floor((left-g.origin.x())/g.resolution))-1)/tile;
  const int x1=std::min(g.nx-1,int(std::floor((right-g.origin.x())/g.resolution))+1)/tile+1;
  const int top=first/tile*stride_,bottom=(last/tile+1)*stride_;
  return tiles_[bottom+x1]-tiles_[bottom+x0] > tiles_[top+x1]-tiles_[top+x0];
}

void Occupancy::resetDiagnostics() {
  blocker=-1;conflict_time=0;conflict_cell.setZero();
  reason.clear();fallback.clear();degraded.clear();actual=C0;
}

bool Occupancy::remaining(const std::vector<Vec>& seed,double begin,double end,Model model) {
  return checkInterval(seed,begin,end,model,nullptr,true);
}

bool Occupancy::check(const std::vector<Vec>& seed,double begin,double end,Model model,Cell* cell) {
  return checkInterval(seed,begin,end,model,cell,false);
}

bool Occupancy::checkInterval(const std::vector<Vec>& seed,double begin,double end,Model model,
                              Cell* cell,bool executing) {
  const auto& g=scene.grid;
  const auto& b=bounds;
  blocker=-1;conflict_time=begin;conflict_cell.setZero();
  reason.clear(); fallback.clear(); actual=model;
  if(cell) cell->planes.clear();
  // Reject historical and inverted queries before expanding the interval.
  // Only the timing margin of an executing span may cross the observation.
  if(!(begin>=scene.stamp && end>=begin)) {reason="uncovered";return false;}
  begin-=b.timing; end+=b.timing;
  if(executing)begin=std::max(scene.stamp,begin);
  const double ego=b.ego+b.extra;
  const double hidden=ego+b.hidden_radius+(end-scene.stamp)*b.hidden_speed;
  if(seed.empty() || !(begin>=scene.stamp && end>=begin && end-scene.stamp<=b.horizon) ||
     !(b.ego>=0 && b.extra>=0 && b.timing>=0 && b.hidden_radius>=0 && b.hidden_speed>=0 &&
       b.hidden_min_radius>=0 && b.hidden_min_radius<=b.hidden_radius) ||
     !std::isfinite(hidden) || !(g.resolution>0)) {reason="uncovered";return false;}
  Vec lo=seed.front(),hi=lo;
  std::array<double,count> support,cut;
  support.fill(-INFINITY);cut.fill(INFINITY);
  for(const Vec& p:seed) {
    if(!p.allFinite()) {reason="invalid-seed";return false;}
    lo=lo.cwiseMin(p);hi=hi.cwiseMax(p);
    for(int i=0;i<count;++i) support[i]=std::max(support[i],normals[i].dot(p));
  }
  double margin=cell?.4:0.;
  Vec low=lo-Vec::Constant(margin),high=hi+Vec::Constant(margin);
  // A cut shared by many blockers keeps the strongest bound in each
  // direction. Test support of the entire seed hull, never its midpoint.
  auto separate=[&](const auto& minSupport,double radius) {
    int axis=-1; double best=2*gap;
    for(int i=0;i<count;++i) {
      const double s=minSupport(i,support[i]+radius+best)-radius-support[i];
      if(s>best) {
        if(!cell)return true;
        axis=i;best=s;
      }
    }
    if(axis<0) return false;
    cut[axis]=std::min(cut[axis],support[axis]+best-gap);
    return true;
  };
  Vec map_hi=g.origin+Vec(g.nx,g.ny)*g.resolution;
  for(int i:{0,4,8,12}) {
    cut[i]=support[i]+margin;
    const Vec n=normals[i];
    const double boundary=n.cwiseMax(0.).dot(map_hi)+n.cwiseMin(0.).dot(g.origin)-hidden;
    if(boundary-support[i]<=2*gap) { reason="unknown"; return false; }
    cut[i]=std::min(cut[i],boundary-gap);
  }
  // Runs are closed rectangles. At a grid line the adjacent row may touch
  // the query at exactly the clearance threshold, just as on the x axis.
  const int first=std::max(0,int(std::floor((low.y()-hidden-2*gap-g.origin.y())/g.resolution))-1);
  int last=std::min(g.ny-1,int(std::floor((high.y()+hidden+2*gap-g.origin.y())/g.resolution))+1);
  // 'hidden' bounds the radius of every static run and growing front.
  // Map edges, moving tracks and corridor planes still apply in free space.
  if(!hasRuns(low.x()-hidden-2*gap,high.x()+hidden+2*gap,first,last))last=-1;
  for(int y=first;y<=last;++y) for(auto& run:rows_[y]) {
    const double radius=run.frontier?std::max(ego+b.hidden_radius,hidden-run.approach):ego;
    const Vec& a=run.a;
    const Vec& z=run.z;
    if((a.array()>high.array()+radius+2*gap).any() || (z.array()<low.array()-radius-2*gap).any())continue;
    auto lower=[&](int axis,double){
      const Vec& n=normals[axis];
      return n.cwiseMax(0.).dot(a)+n.cwiseMin(0.).dot(z);
    };
    if(!separate(lower,radius)) {
      const double travel=radius-ego-b.hidden_radius;
      if(run.wall_begin!=run.wall_end && travel>0 && separate([&](int axis,double needed){
        const double direct=lower(axis,needed);
        // A tangent plus quarter-turn adds at most (pi/2-1)*r. Skip
        // normals that cannot separate even with this maximum excess.
        if(direct+(M_PI/2-1)*b.hidden_min_radius<=needed)return direct;
        return direct+detour(run,axis,travel);
      },radius))continue;
      conflict_cell=lo.cwiseMax(a).cwiseMin(z);
      reason=run.unknown?"unknown":"clearance";return false;
    }
  }
  if(model!=C0 && !scene.tracks.empty()) {
    // Check all targets in time order. The prediction resolves intervals,
    // so use the smaller ID to break ties within the same interval.
    const int parts=std::max(1,int(std::ceil((end-begin)/.1)));
    for(int j=0;j<parts;++j) {
      const double a=begin+(end-begin)*j/parts,z=begin+(end-begin)*(j+1)/parts;
      const Track* hit=nullptr;
      bool moving=false;
      for(const auto& t:scene.tracks) {
        // Age a lost target from its last measurement, never from the next scan.
        if(!t.moving)continue;
        moving=true;
        auto r=reach(t,a,z,model,b);
        if(!r.valid) {conflict_time=a;blocker=t.id;reason=r.reason;return false;}
        if(r.model!=model) {degraded=fallback=r.reason;actual=r.model;}
        if((!hit || t.id<hit->id) && !separate([&](int axis,double){return -r.support(-normals[axis]);},ego+t.radius))
          hit=&t;
      }
      if(hit) {
        conflict_time=a;blocker=hit->id;reason="dynamic";
        conflict_cell=hit->p;  // Last measured centre, not a predicted contact point.
        return false;
      }
      if(!moving)break;
    }
  }
  if(cell) for(int i=0;i<count;++i)
    if(std::isfinite(cut[i])) cell->planes.push_back({normals[i],cut[i]});
  return true;
}
}  // namespace tgh
