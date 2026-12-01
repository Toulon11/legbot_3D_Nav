#include "a_star/a_star_search.h"
#include "pybind11/eigen.h"
#include "pybind11/pybind11.h"
#include "pybind11/functional.h"
#include "pybind11/stl.h"
#include <unordered_map>
#include <unordered_set>
#include <set>
#include <array>

namespace py = pybind11;
using namespace pybind11::literals;

// Exact, absolute-coordinate records populated by the existing authoritative
// reader. Only map invalidation may erase them; no inferred fast-path costs.
struct RecordCache {
  using Key=std::array<int,3>;
  using Value=std::tuple<double,double,double,std::int64_t,double,double,int>;
  struct Hash {size_t operator()(const Key &k) const {
    size_t h=0;for(int v:k)h^=std::hash<int>{}(v)+0x9e3779b9+(h<<6)+(h>>2);return h;
  }};
  std::unordered_map<Key,Value,Hash> records;
  std::unordered_map<Key,std::unordered_set<Key,Hash>,Hash> groups;
  std::set<Key> queried;
  std::string context;
  std::size_t hits=0,misses=0;
  int block=32;
  static int div(int x,int b){return x/b-(x%b<0);}
  Key tile(const Key &k) const{return {k[0],div(k[1],block),div(k[2],block)};}
  void clear(){records.clear();groups.clear();}
  void begin(const std::string &scope,int size){
    if(scope!=context||size!=block){clear();context=scope;block=size;}
    queried.clear();hits=misses=0;
  }
  void erase(const std::vector<Key> &tiles){
    std::unordered_set<Key,Hash> affected;
    for(const auto &t:tiles){auto i=groups.find(t);if(i!=groups.end())
      affected.insert(i->second.begin(),i->second.end());}
    for(const auto &k:affected){auto i=records.find(k);if(i==records.end())continue;
      Key owner=tile({std::get<6>(i->second),k[1],k[2]});
      for(const auto &t:{tile(k),owner}){auto group=groups.find(t);if(group==groups.end())continue;
        group->second.erase(k);if(group->second.empty())groups.erase(group);}
      records.erase(i);}
  }
  Value read(int layer,int row,int col,int first,int x0,int y0,const Astar::IntervalCellReader &reader){
    Key key{layer+first,row+x0,col+y0};auto t=tile(key);queried.insert(t);
    auto found=records.find(key);Value value;
    if(found!=records.end()){++hits;value=found->second;}
    else{
      ++misses;value=reader(layer,row,col);std::get<6>(value)+=first;
      if(records.size()>=200000)clear();
      records.emplace(key,value);groups[t].insert(key);
      groups[tile({std::get<6>(value),key[1],key[2]})].insert(key);
    }
    queried.insert(tile({std::get<6>(value),key[1],key[2]}));
    std::get<6>(value)-=first;return value;
  }
};

PYBIND11_MODULE(a_star, m) {
  py::class_<RecordCache,std::shared_ptr<RecordCache>>(m,"RecordCache")
      .def(py::init<>()).def("begin",&RecordCache::begin).def("clear",&RecordCache::clear)
      .def("erase_tiles",&RecordCache::erase).def("read_tiles",[](const RecordCache &c){
        return std::vector<RecordCache::Key>(c.queried.begin(),c.queried.end());})
      .def("stats",[](const RecordCache &c){return py::dict("hits"_a=c.hits,"misses"_a=c.misses,"records"_a=c.records.size());});
  // enum
  py::enum_<HeuristicType>(m, "HeuristicType")
      .value("EUCLIDEAN", HeuristicType::kEuclidean)
      .value("MANHATTAN", HeuristicType::kManhattan)
      .value("DIAGONAL", HeuristicType::kDiagonal)
      .export_values();

  auto pyAstar = py::class_<Astar>(m, "Astar");
  pyAstar
      .def(py::init<HeuristicType>(),
           py::arg("h_type") = HeuristicType::kDiagonal)
      .def("init", &Astar::Init)
      .def("init_accessor", &Astar::InitAccessor)
      .def("init_surface_accessor", &Astar::InitSurfaceAccessor)
      .def("init_interval_accessor", &Astar::InitIntervalAccessor)
      .def("init_cached_interval_accessor",[](Astar &a,double threshold,int layers,int rows,int cols,
            double resolution,double step,Astar::IntervalCellReader reader,std::shared_ptr<RecordCache> cache,
            int first,int x0,int y0){
        a.InitIntervalAccessor(threshold,layers,rows,cols,resolution,step,
            [reader,cache,first,x0,y0](int k,int x,int y){return cache->read(k,x,y,first,x0,y0,reader);});
      })
      .def("get_search_node_count", &Astar::GetSearchNodeCount)
      .def("set_time_limit", &Astar::SetTimeLimit)
      .def("timed_out", &Astar::TimedOut)
      .def("set_blocked_edge_radius", &Astar::SetBlockedEdgeRadius)
      .def("set_surface_step_limit", &Astar::SetSurfaceStepLimit)
      .def("set_passage_clearance", &Astar::SetPassageClearance)
      .def("get_blocked_edges", &Astar::GetBlockedEdges)
      .def("search", &Astar::Search)
      .def("search_towards", &Astar::SearchTowards,py::arg("start"),py::arg("goal"),
           py::arg("goal_height"),py::arg("stop"),py::arg("accept_goal")=true)
      .def("get_partial_result_matrix", &Astar::GetPartialResultMatrix)
      .def("select_maximum_progress", &Astar::SelectMaximumProgress,
           py::arg("start"),py::arg("goal"),py::arg("height"),py::arg("stop"),py::arg("budget")=0.)
      .def("debug", &Astar::Debug)
      .def("get_result_matrix", &Astar::GetResultMatrix)
      .def("get_cost_layer", &Astar::GetCostLayer)
      .def("get_ele_layer", &Astar::GetEleLayer)
      .def("get_visited_set", &Astar::GetVisitedSet);
}
