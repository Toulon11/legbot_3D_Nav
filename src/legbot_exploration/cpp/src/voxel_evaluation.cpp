// Independent measurement map. Never connected to navigation or inflated maps.
#include <pybind11/pybind11.h>
#include <pybind11/numpy.h>
#include <array>
#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_map>
#include <unordered_set>
#include <stdexcept>
#include <vector>
#include <string>
namespace py=pybind11;
using namespace pybind11::literals;
using Key=std::array<int,3>;
struct Hash {size_t operator()(const Key &k)const {
  size_t h=0;for(auto v:k)h^=std::hash<int>{}(v)+0x9e3779b9+(h<<6)+(h>>2);return h;
}};
struct Cell {double odds=0,stamp=-1,base=0;bool hit=false;};
class VoxelMap {
 double r_,sample_,hit_,miss_,lo_,hi_,threshold_;
 std::unordered_map<Key,Cell,Hash> cells_;
 std::unordered_map<Key,std::array<double,3>,Hash> samples_;
 std::unordered_map<std::string,double> stamps_;
 size_t frames_=0,rejected_=0;
 Key key(const std::array<double,3>&p,double r)const {
   return {int(std::floor(p[0]/r)),int(std::floor(p[1]/r)),int(std::floor(p[2]/r))};
 }
 void update(const Key &k,double stamp,bool hit) {
  auto &c=cells_[k];
  // ROS float-to-nanosecond conversion may differ by one nanosecond between
  // registered hits and a raw-return free-only stream from the same scan.
  constexpr double epsilon=1e-8;
  if(stamp<c.stamp-epsilon)return;
  if(stamp>c.stamp+epsilon){c.base=c.odds;c.stamp=stamp;c.hit=hit;}
  else c.hit=c.hit||hit;
  c.odds=std::clamp(c.base+(c.hit?hit_:miss_),lo_,hi_);
 }
 public:
 VoxelMap(double resolution,double sample,double hit,double miss,double lo,double hi,double threshold):
 r_(resolution),sample_(sample),hit_(hit),miss_(miss),lo_(lo),hi_(hi),threshold_(threshold) {
  for(double v:{r_,sample_,hit_,miss_,lo_,hi_,threshold_})
    if(!std::isfinite(v))throw std::invalid_argument("nonfinite measurement parameters");
  if(!(r_>=.001&&r_<=10&&sample_>=.001&&sample_<=10&&hit_>0&&miss_<0&&lo_<0&&hi_>threshold_&&threshold_>0))
    throw std::invalid_argument("invalid measurement map parameters");
 }
 bool observe(py::array_t<double,py::array::c_style|py::array::forcecast> input,
              py::array_t<double,py::array::c_style|py::array::forcecast> origin,
              double stamp,const std::string &sensor,double minimum,double maximum,bool free_only=false) {
  if(input.ndim()!=2||input.shape(1)!=3||origin.ndim()!=1||origin.size()!=3||!std::isfinite(stamp)||
     !(minimum>=0&&maximum>minimum&&maximum<1000))throw std::invalid_argument("invalid rays");
  auto a=input.unchecked<2>();auto o=origin.unchecked<1>();
  std::array<double,3> start{o(0),o(1),o(2)};
  for(auto v:start)if(!std::isfinite(v)||std::abs(v)>1e6)throw std::invalid_argument("nonfinite sensor origin");
  if(stamps_.count(sensor)&&stamp<=stamps_[sensor]){++rejected_;return false;}
  stamps_[sensor]=stamp;++frames_;
  std::unordered_set<Key,Hash> hits,free;
  py::gil_scoped_release release;
  for(py::ssize_t n=0;n<input.shape(0);++n) {
   std::array<double,3> p{a(n,0),a(n,1),a(n,2)},delta{};double d2=0;
   bool finite=true;for(int j=0;j<3;++j){finite &=std::isfinite(p[j])&&std::abs(p[j])<=1e6;delta[j]=p[j]-start[j];d2+=delta[j]*delta[j];}
   if(!finite||d2<minimum*minimum)continue;
   if(free_only) {
    if(d2<=maximum*maximum)continue; // Only finite beyond-range returns prove this channel.
    const double scale=maximum/std::sqrt(d2);
    for(int j=0;j<3;++j){delta[j]*=scale;p[j]=start[j]+delta[j];}
    d2=maximum*maximum;
   } else if(d2>maximum*maximum+1e-6)continue;
   const Key end=key(p,r_);
   if(!free_only){
    hits.insert(end);auto existing=cells_.find(end);
    if(existing==cells_.end()||stamp>=existing->second.stamp-1e-8)samples_[key(p,sample_)]=p;
   }
   Key at=key(start,r_);std::array<int,3> step{};std::array<double,3> next{},stride{};
   for(int j=0;j<3;++j){
    step[j]=(delta[j]>0)-(delta[j]<0);
    next[j]=step[j]?(((at[j]+(step[j]>0))*r_-start[j])/delta[j]):std::numeric_limits<double>::infinity();
    stride[j]=step[j]?r_/std::abs(delta[j]):std::numeric_limits<double>::infinity();
   }
   const int budget=int(std::ceil(maximum/r_))*3+6;
   double entry=0.;
   for(int i=0;i<budget&&at!=end;++i){
    if(entry*std::sqrt(d2)>=minimum)free.insert(at);
    const double t=*std::min_element(next.begin(),next.end());
    if(t>1.+1e-9)break;
    for(int j=0;j<3;++j)if(next[j]<=t+1e-12){at[j]+=step[j];next[j]+=stride[j];}
    entry=t;
   }
  }
  // All same-frame hit endpoints take precedence over free traversals.
  for(const auto &k:free)if(!hits.count(k)) {
   update(k,stamp,false);
  }
  for(const auto &k:hits)update(k,stamp,true);
  return true;
 }
 py::array_t<int> occupied()const {
  std::vector<Key> keys;for(const auto &[k,c]:cells_)if(c.odds>=threshold_)keys.push_back(k);
  std::sort(keys.begin(),keys.end());py::array_t<int> out({py::ssize_t(keys.size()),py::ssize_t(3)});
  auto a=out.mutable_unchecked<2>();for(size_t i=0;i<keys.size();++i)for(int j=0;j<3;++j)a(i,j)=keys[i][j];return out;
 }
 py::array_t<double> points()const {
  std::vector<std::array<double,3>> points;
  for(const auto &[k,p]:samples_){auto it=cells_.find(key(p,r_));if(it!=cells_.end()&&it->second.odds>=threshold_)points.push_back(p);}
  py::array_t<double> out({py::ssize_t(points.size()),py::ssize_t(3)});auto a=out.mutable_unchecked<2>();
  for(size_t i=0;i<points.size();++i)for(int j=0;j<3;++j)a(i,j)=points[i][j];return out;
 }
 py::dict stats()const {return py::dict("frames"_a=frames_,"rejected_frames"_a=rejected_,"allocated_voxels"_a=cells_.size());}
};
PYBIND11_MODULE(_legbot_voxel_eval,m) {
 py::class_<VoxelMap>(m,"VoxelMap").def(py::init<double,double,double,double,double,double,double>())
 .def("observe",&VoxelMap::observe,py::arg("input"),py::arg("origin"),py::arg("stamp"),
     py::arg("sensor"),py::arg("minimum"),py::arg("maximum"),py::arg("free_only")=false).def("occupied",&VoxelMap::occupied).def("points",&VoxelMap::points).def("stats",&VoxelMap::stats);
}
