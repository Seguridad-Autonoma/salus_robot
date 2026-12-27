// Offline probe only. No ROS graph or publishers.
#include <algorithm>
#include <nav2_costmap_2d/footprint_collision_checker.hpp>

extern "C" double arc_cost(
  unsigned char * grid, unsigned int width, unsigned int height,
  double resolution, double ox, double oy, double x, double y, double yaw)
{
  using namespace nav2_costmap_2d;
  Costmap2D map(width, height, resolution, ox, oy, 0);
  std::copy_n(grid, width * height, map.getCharMap());
  FootprintCollisionChecker<Costmap2D *> checker(&map);
  Footprint fp(4);
  // nav2_core_real.yaml with 5 cm padding.
  fp[0].x = fp[1].x = 1.10;
  fp[2].x = fp[3].x = -0.17;
  fp[0].y = fp[3].y = 0.43;
  fp[1].y = fp[2].y = -0.43;
  return checker.footprintCostAtPose(x, y, yaw, fp);
}
