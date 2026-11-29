#pragma once
// Geometry-only height projection. No ROS, SDK, motion or start-cell clearing.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <random>
#include <stdexcept>
#include <vector>

namespace lite2_height {
struct Point { double x, y, z; };
struct Plane {
  double a=0, b=0, c=0, rms=0, ratio=0;
  int inliers=0;
  bool valid=false;
  double z(double x,double y) const {return a*x+b*y+c;}
};
struct Leaf {double x,y,z,size; bool occupied;};
struct Geometry {int width,height;double resolution,ox,oy;};
struct Settings {
  double robot_height_upper=.50, vertical_margin=.20;
  double min_obstacle_height=.03, patch_radius=1.5;
};
struct Column {
  float floor_z = std::numeric_limits<float>::quiet_NaN();
  float first_occupied_z = std::numeric_limits<float>::quiet_NaN();
  float observed_free_height = 0.0f;
};
struct Projection {
  std::vector<int8_t> cells;
  std::vector<Column> columns;
  int known_free=0, occupied=0, unknown=0, overhead_leaves=0;
};

inline Plane fit_floor(const std::vector<Point>& points,const Point& base) {
  std::vector<Point> candidates;
  for(const auto& p:points) {
    double r=std::hypot(p.x-base.x,p.y-base.y), h=p.z-base.z;
    if(std::isfinite(p.x)&&std::isfinite(p.y)&&std::isfinite(p.z)&&
       r>=.8&&r<=3.&&h>=-.70&&h<=-.08)candidates.push_back(p);
  }
  Plane best;
  if(candidates.size()<100)return best;
  if(candidates.size()>2400) {
    std::vector<Point> sampled;
    for(size_t i=0;i<2400;i++)sampled.push_back(candidates[i*candidates.size()/2400]);
    candidates.swap(sampled);
  }
  std::mt19937 rng(42);
  for(int trial=0;trial<120;trial++) {
    const auto& p=candidates[rng()%candidates.size()];
    const auto& q=candidates[rng()%candidates.size()];
    const auto& r=candidates[rng()%candidates.size()];
    double ux=q.x-p.x,uy=q.y-p.y,uz=q.z-p.z;
    double vx=r.x-p.x,vy=r.y-p.y,vz=r.z-p.z;
    double nx=uy*vz-uz*vy,ny=uz*vx-ux*vz,nz=ux*vy-uy*vx;
    double norm=std::sqrt(nx*nx+ny*ny+nz*nz);
    if(norm<1e-5||std::abs(nz)/norm<std::cos(12.*3.141592653589793/180.))continue;
    Plane current;current.a=-nx/nz;current.b=-ny/nz;
    current.c=(nx*p.x+ny*p.y+nz*p.z)/nz;
    double height=base.z-current.z(base.x,base.y);
    if(height<.10||height>.65)continue;
    double error=0,xmin=1e9,xmax=-1e9,ymin=1e9,ymax=-1e9;
    for(const auto& v:candidates) {
      double residual=std::abs(v.z-current.z(v.x,v.y));
      if(residual<=.025) {
        current.inliers++;error+=residual*residual;
        xmin=std::min(xmin,v.x);xmax=std::max(xmax,v.x);
        ymin=std::min(ymin,v.y);ymax=std::max(ymax,v.y);
      }
    }
    current.ratio=double(current.inliers)/candidates.size();
    current.rms=current.inliers?std::sqrt(error/current.inliers):1e9;
    current.valid=current.inliers>=100&&current.ratio>=.25&&current.rms<=.02&&xmax-xmin>=.8&&ymax-ymin>=.8;
    if(current.valid&&(current.inliers>best.inliers||
       (current.inliers==best.inliers&&current.rms<best.rms)))best=current;
  }
  return best;
}

inline int lower_index(double value,double origin,double resolution) {
  double scaled=(value-origin)/resolution,nearest=std::round(scaled);
  // ROS float32 resolution/origin accumulated roundoff, at most 0.5 um at 5 cm.
  if(std::abs(scaled-nearest)<1e-5)scaled=nearest;
  return static_cast<int>(std::floor(scaled));
}

inline Projection project(const Geometry& g,const std::vector<int8_t>& original,
                          const std::vector<Leaf>& leaves,const Plane& floor,
                          const Point& base,const Settings& settings) {
  if(g.width<=0||g.height<=0||!std::isfinite(g.resolution)||g.resolution<=0||
     original.size()!=size_t(g.width*g.height)||!floor.valid||
     !std::isfinite(settings.robot_height_upper)||settings.robot_height_upper<=0||
     !std::isfinite(settings.vertical_margin)||settings.vertical_margin<.15||
     !std::isfinite(settings.patch_radius)||settings.patch_radius<=0)
    throw std::invalid_argument("invalid/unverified height projection input");
  Projection result;
  result.cells=original;
  result.columns.resize(original.size());
  std::vector<std::vector<std::pair<double,double>>> free_ranges(original.size());
  const double required_height=settings.robot_height_upper+settings.vertical_margin;
  const double half_cell=g.resolution*.5;
  const double floor_variation=(std::abs(floor.a)+std::abs(floor.b))*half_cell;
  for(int y=0;y<g.height;y++)for(int x=0;x<g.width;x++) {
    double wx=g.ox+(x+.5)*g.resolution,wy=g.oy+(y+.5)*g.resolution;
    if(std::hypot(wx-base.x,wy-base.y)<=settings.patch_radius) {
      int i=y*g.width+x;
      result.columns[i].floor_z=floor.z(wx,wy);
      result.cells[i]=-1;
    }
  }

  for(const auto& leaf:leaves) {
    if(!std::isfinite(leaf.x)||!std::isfinite(leaf.y)||!std::isfinite(leaf.z)||
       !std::isfinite(leaf.size)||leaf.size<=0)continue;
    double half=leaf.size*.5;
    if(std::abs(leaf.x-base.x)>settings.patch_radius+half||
       std::abs(leaf.y-base.y)>settings.patch_radius+half)continue;
    int x0=lower_index(leaf.x-half,g.ox,g.resolution);
    int y0=lower_index(leaf.y-half,g.oy,g.resolution);
    int x1=lower_index(leaf.x+half,g.ox,g.resolution)-1;
    int y1=lower_index(leaf.y+half,g.oy,g.resolution)-1;
    bool overhead=false;
    for(int y=std::max(0,y0);y<=std::min(g.height-1,y1);y++)
      for(int x=std::max(0,x0);x<=std::min(g.width-1,x1);x++) {
        int i=y*g.width+x;
        auto& column=result.columns[i];
        if(!std::isfinite(column.floor_z))continue;
        double low=column.floor_z-floor_variation+settings.min_obstacle_height;
        double high=column.floor_z+floor_variation+required_height;
        double bottom=leaf.z-half, top=leaf.z+half;
        if(top<=low)continue;
        if(leaf.occupied) {
          if(!std::isfinite(column.first_occupied_z)||bottom<column.first_occupied_z)
            column.first_occupied_z=bottom;
          if(bottom<high)result.cells[i]=100;
          else overhead=true;
        } else {
          free_ranges[i].emplace_back(bottom,top);
        }
      }
    if(overhead)result.overhead_leaves++;
  }

  constexpr double voxel_roundoff=1e-6;
  for(size_t i=0;i<result.columns.size();i++) {
    auto& column=result.columns[i];
    if(!std::isfinite(column.floor_z))continue;
    double low=column.floor_z-floor_variation+settings.min_obstacle_height;
    double high=column.floor_z+floor_variation+required_height;
    double covered=low;
    auto& ranges=free_ranges[i];
    std::sort(ranges.begin(),ranges.end());
    for(const auto& range:ranges) {
      if(range.first>covered+voxel_roundoff)break;
      covered=std::max(covered,range.second);
    }
    if(std::isfinite(column.first_occupied_z))
      covered=std::min(covered,double(column.first_occupied_z));
    column.observed_free_height=covered>low ? covered-column.floor_z : 0.0;
    if(result.cells[i]!=100&&covered+voxel_roundoff>=high)result.cells[i]=0;
    if(result.cells[i]<0)result.unknown++;
    else if(result.cells[i]>=50)result.occupied++;
    else result.known_free++;
  }
  return result;
}
} // namespace lite2_height
