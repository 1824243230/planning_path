#include "plan_env/ray_layers.h"
#include <algorithm>
#include <array>

namespace tgh {
bool RayLayers::scan(Vec sensor, const std::vector<Eigen::Vector3d>& points,
                     const std::vector<Track>& tracks, double range, double sensor_z) {
  struct Beam { Vec p; double distance=INFINITY; };
  constexpr int bins=1800;
  std::array<Beam,bins> beams;
  std::array<Beam,bins> free_rays;
  for(const auto& p:points) {
    if(!p.allFinite() || p.z()>1.8) continue;
    const Vec d=p.head<2>()-sensor;
    const double distance=d.norm();
    if(distance<.3) continue;
    int index=int(std::lround(std::atan2(d.y(),d.x())*bins/(2*M_PI))+bins)%bins;
    if(p.z()>=.25) {
      if(distance<beams[index].distance) beams[index]={p.head<2>(),distance};
    } else if(floorReturn(p.z(),sensor_z)) {
      // In a long aisle the only measured return may be the floor. Only
      // the part of that beam above the obstacle cut-off is evidence.
      const double fraction=(sensor_z-.25)/(sensor_z-p.z());
      Beam& ray=free_rays[index];
      if(!std::isfinite(ray.distance) || fraction*distance>ray.distance)
        ray={sensor+fraction*d,fraction*distance};
    }
  }
  const auto& g=grid_;
  evidence_.assign(g.cells.size(),0);
  auto& evidence=evidence_;
  grid_.beam_samples.clear();
  // Retain an actual free return along each visited quadrant of a cell.
  // A later ray can pass closer to a visibility boundary than the first.
  // The first sample of the scan remains the sensor itself.
  std::vector<unsigned char> quadrants(g.cells.size(),0);
  // Aggregate once per frame. An endpoint takes precedence over all free
  // rays, including a return at a different elevation.
  auto add=[&](Vec p,unsigned char code,const Vec& direction,double length){
    const Vec q=(p-g.origin)/g.resolution;
    auto cell=q.array().floor().cast<int>().eval();
    if(cell.x()<0||cell.y()<0||cell.x()>=g.nx||cell.y()>=g.ny) return;
    const size_t id=cell.y()*g.nx+cell.x();
    if(code==3) {
      // The surface point and the direction used to clear it must come
      // from the same measurement, even after viewing a cell from a turn.
      endpoints_.insert_or_assign(id,Hit{p,direction});
    }
    if(code==1 && g.cells[id]==1) {
      const auto it=endpoints_.find(id);
      if(it!=endpoints_.end()){
        if(std::abs(it->second.view.dot(direction))<.5)return;
        Vec d=it->second.point-sensor;
        // A clipped beam may enter the last cell without reaching its wall.
        if(d.dot(direction)>=length)return;
        // Passing through a different corner of the same voxel is not
        // evidence that the previously measured surface has disappeared.
        if(std::abs(d.x()*direction.y()-d.y()*direction.x())>.25*g.resolution)return;
      }
    }
    auto& entry=evidence[id];
    if(code==1 && entry<=1 && quadrants[id]!=15) {
      const int quadrant=(q.x()>=cell.x()+.5)+2*(q.y()>=cell.y()+.5);
      const unsigned char bit=1u<<quadrant;
      if(!(quadrants[id]&bit)) {
        quadrants[id]|=bit;
        grid_.beam_samples.push_back(p);
      }
    }
    entry=std::max(entry,code);
  };
  bool valid=false;
  for(int i=0;i<bins;++i) {
    const bool hit=std::isfinite(beams[i].distance);
    const Beam& b=hit?beams[i]:free_rays[i];
    if(!std::isfinite(b.distance)) continue;
    valid=true;
    Vec direction=(b.p-sensor)/b.distance;
    const double length=std::min(b.distance,range);
    if(hit && b.distance<=range) {
      bool dynamic=false;
      for(const Track& t:tracks)
        if(t.moving && t.trusted && (t.p-b.p).norm()<=t.radius) dynamic=true;
      add(b.p,dynamic?2:3,direction,length);
    }
    for(double s=0;s<length;s+=.4*g.resolution)
      add(sensor+s*direction,1,direction,length);
  }
  for(size_t i=0;i<evidence.size();++i) {
    if(evidence[i]==3) {
      grid_.cells[i]=1;
      misses_[i]=0;
    } else if(evidence[i]==1 && (grid_.cells[i]!=1 || ++misses_[i]>=threshold_)) {
      if(grid_.cells[i]==1)endpoints_.erase(i);
      grid_.cells[i]=0;
      misses_[i]=0;
    } else if(evidence[i]==2) misses_[i]=0;
  }
  // Free samples whose cell finally received a return cannot serve as
  // wall hits. Keep only an actual endpoint for a measured static cell.
  auto& samples=grid_.beam_samples;
  samples.erase(std::remove_if(samples.begin(),samples.end(),[&](Vec p){
    return !visibleFree(p);
  }),samples.end());
  for(const auto& [id,hit]:endpoints_)if(evidence[id]==3)samples.push_back(hit.point);
  grid_.current_scan=valid;
  return valid;
}

bool RayLayers::visibleFree(Vec p) const {
  const auto c=((p-grid_.origin)/grid_.resolution).array().floor().cast<int>().eval();
  return !evidence_.empty() && grid_.at(c.x(),c.y())==0 &&
         evidence_[c.y()*grid_.nx+c.x()]==1;
}

Grid RayLayers::inflated(double radius) const {
  Grid out=grid_;
  expandObstacles(radius,out.cells);
  return out;
}

void RayLayers::inflateCells(double radius, std::vector<char>& cells) const {
  cells=grid_.cells;
  expandObstacles(radius,cells);
}

void RayLayers::expandObstacles(double radius, std::vector<char>& cells) const {
  const int n=std::ceil(radius/grid_.resolution);
  for(int y=0;y<grid_.ny;++y)
    for(int x=0;x<grid_.nx;++x) if(grid_.at(x,y)==1)
      for(int j=std::max(0,y-n);j<=std::min(y+n,grid_.ny-1);++j)
        for(int i=std::max(0,x-n);i<=std::min(x+n,grid_.nx-1);++i)
          if((i-x)*(i-x)+(j-y)*(j-y)<=n*n) cells[j*grid_.nx+i]=1;
}
}  // namespace tgh
