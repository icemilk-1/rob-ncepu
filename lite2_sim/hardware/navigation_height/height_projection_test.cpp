#include "height_projection.hpp"
#include <cassert>
#include <iostream>
using namespace lite2_height;
int main() {
  Geometry g{40,40,.05,-1.,-1.};Settings settings;settings.patch_radius=1.;Point base{0,0,.4};
  Plane floor;floor.valid=true;floor.c=0.;
  std::vector<int8_t> original(1600,0);original[20*40+20]=100;
  std::vector<Leaf> leaves{{.025,.025,1.075,.05,true}};
  auto missing=project(g,original,leaves,floor,base,settings);
  assert(missing.cells[20*40+20]==-1); // overhead absence never invents free space
  leaves.push_back(Leaf{.025,.025,.30,.05,false});
  auto incomplete=project(g,original,leaves,floor,base,settings);
  assert(incomplete.cells[20*40+20]==-1); // isolated free returns cannot establish clearance
  for(int z=0;z<15;z++)leaves.push_back(Leaf{.025,.025,.025+.05*z,.05,false});
  auto clear=project(g,original,leaves,floor,base,settings);
  assert(clear.cells[20*40+20]==0);assert(clear.overhead_leaves==1);
  assert(std::abs(clear.columns[20*40+20].first_occupied_z-1.05)<1e-6);
  assert(clear.columns[20*40+20].observed_free_height>.70);
  assert(std::isnan(clear.columns[0].floor_z));
  leaves.push_back(Leaf{.025,.025,.12,.05,true});
  assert(project(g,original,leaves,floor,base,settings).cells[20*40+20]==100);
  leaves.back().z=.69; // body upper bound + 20 cm margin still blocks
  assert(project(g,original,leaves,floor,base,settings).cells[20*40+20]==100);
  assert(original[20*40+20]==100); // original map/tree never modified
  bool invalid=false;try{Plane bad;project(g,original,leaves,bad,base,settings);}catch(const std::invalid_argument&){invalid=true;}
  assert(invalid);
  std::vector<Point> points;
  for(int x=-20;x<=20;x++)for(int y=-20;y<=20;y++)
    points.push_back(Point{x*.1,y*.1,((x+y)%3)*.001});
  auto fitted=fit_floor(points,base);
  assert(fitted.valid);assert(std::abs(fitted.z(0,0))<.005);
  assert(fitted.inliers>=100&&fitted.rms<.005);
  assert(!fit_floor(std::vector<Point>{{0,0,0}},base).valid);
  assert(clear.cells[0]==original[0]); // outside local patch is unchanged
  std::cout<<"HEIGHT_PROJECTION_TESTS_PASSED floor_rms="<<fitted.rms<<"\n";
}
