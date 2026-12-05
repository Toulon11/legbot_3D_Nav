#include "legbot_exploration/reference_path.hpp"
#include <cassert>
#include <limits>
using Point=std::array<double,3>;
using legbot_exploration::prepare_reference_path;
int main() {
  // Both former 0.5/0.8m filters could erase the first short corner.
  const std::vector<Point> corner{{.2,0.,.5},{.2,.2,.5},{.2,.4,.5}};
  assert(prepare_reference_path(corner,.001)==corner);
  const std::vector<Point> shallow{{0.,0.,0.},{.2,0.,0.},{.4,.02,0.},{.6,.06,0.},{.8,.12,0.}};
  assert(prepare_reference_path(shallow,.001)==shallow);
  const std::vector<Point> stair{{0.,0.,0.},{.2,0.,.15},{.4,0.,.3},{.6,0.,.45}};
  assert(prepare_reference_path(stair,.001)==stair);
  const std::vector<Point> loop{{0.,0.,0.},{1.,0.,0.},{0.,0.,0.}};
  assert(prepare_reference_path(loop,.001)==loop); // Not a global set/dedup.
  const std::vector<Point> duplicates{{0.,0.,0.},{0.,0.,0.},{.2,0.,0.},{.2,0.,0.},{1.,0.,0.},{1.0005,0.,0.}};
  auto cleaned=prepare_reference_path(duplicates,.001);
  assert(cleaned.size()==3 && cleaned.front()==duplicates.front() && cleaned.back()==duplicates.back());
  assert(prepare_reference_path({},.001).empty());
  assert(prepare_reference_path({Point{1.,2.,3.},Point{1.,2.,3.}},0.).size()==1);
  // Numerical cleanup is bounded to millimetres, never another map-cell filter.
  for(double value:{-.1,.02,std::numeric_limits<double>::infinity()}) {
    bool rejected=false;try{prepare_reference_path(corner,value);}catch(const std::invalid_argument &){rejected=true;}assert(rejected);
  }
  bool rejected=false;try{prepare_reference_path({Point{0.,0.,std::numeric_limits<double>::quiet_NaN()}},.001);}catch(const std::invalid_argument &){rejected=true;}assert(rejected);
}
