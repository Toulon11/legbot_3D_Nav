#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <optional>
#include <queue>
#include <set>
#include <stdexcept>
#include <tuple>
#include <vector>

namespace legbot_exploration {

// Each discovery scope gets one opportunity to inspect a rejected task.
// A local rejection must not suppress its global/review pass, while a
// completed review must not starve later tasks on every bounded callback.
struct DistanceBandDiscovery {
  std::array<std::set<std::uint64_t>,3> completed;
  std::set<std::uint64_t> &unavailable(int phase) {return completed.at(phase);}
  bool reopen(std::uint64_t cid) {
    bool changed=false;
    for(auto &scope:completed)changed=scope.erase(cid)>0 || changed;
    return changed;
  }
  std::set<std::uint64_t> exclusions(int phase,const std::set<std::uint64_t> &compared,
                                  const std::set<std::uint64_t> &revisit) const {
    auto excluded=compared;
    for(auto cid:revisit)excluded.erase(cid);
    const auto &done=completed.at(phase);excluded.insert(done.begin(),done.end());
    return excluded;
  }
  std::size_t size() const {return completed[0].size()+completed[1].size()+completed[2].size();}
};

// Retain routes across bands. Geometry/admission remain in the PCT backend.
// Each cluster contributes its first fully reachable center-ranked station;
// the heap compares those cluster routes by actual length.
class DistanceBandSelection {
 public:
  struct Entry {
    std::size_t id,cells;
    double predicted;
    bool checked=false,partial=false;
    std::optional<double> length;
    std::uint64_t cluster;
    std::array<double,2> station;
  };
  DistanceBandSelection(double width=1.,double tie=.2,double arrival_margin=0.,double epsilon=.001)
      :width_(width),tie_(tie),arrival_margin_(arrival_margin),epsilon_(epsilon) {
    if(!std::isfinite(width) || width<=0. || !std::isfinite(tie) || tie<0. ||
       !std::isfinite(arrival_margin) || arrival_margin<0. || !std::isfinite(epsilon) || epsilon<0.)
      throw std::invalid_argument("invalid distance bands");
  }
  void offer(std::size_t id,double predicted,std::size_t cells,
             std::optional<std::uint64_t> cluster=std::nullopt,std::array<double,2> station={0.,0.}) {
    if(!std::isfinite(predicted) || predicted<0. ||
       !std::isfinite(station[0]) || !std::isfinite(station[1]))
      throw std::invalid_argument("invalid station distance");
    if(indices_.count(id))return;
    indices_[id]=entries_.size();const auto owner=cluster.value_or(id);
    entries_.push_back({id,cells,predicted,false,false,std::nullopt,owner,station});
    groups_[owner].entries.push_back(id);
    if(!origin_ || predicted<*origin_) {origin_=predicted;band_=0;}
    refresh(owner);
  }
  void checked(std::size_t id,std::optional<double> length,bool partial=false) {
    if(length && (!std::isfinite(*length) || *length<0.))throw std::invalid_argument("invalid path length");
    auto &e=entry(id);e.checked=true;e.length=length;e.partial=partial;refresh(e.cluster);
  }
  void retry(std::size_t id) {auto &e=entry(id);e.checked=false;e.length.reset();refresh(e.cluster);}
  void relocate(std::size_t id,double predicted) {
    if(!std::isfinite(predicted) || predicted<0.)throw std::invalid_argument("invalid station distance");
    // Updating a distance is not a new search. In particular a stationary
    // RL body's millimetre motion must not erase completed band expansion.
    entry(id).predicted=predicted;origin_.reset();
    for(const auto &e:entries_)origin_=origin_?std::min(*origin_,e.predicted):e.predicted;
  }
  void restart_bands() {band_=0;} // Explicitly re-anchor after real movement.
  std::optional<std::size_t> next(std::optional<std::uint64_t> cluster=std::nullopt) const {
    const Entry *best=nullptr;
    for(const auto &e:entries_)if((!cluster || e.cluster==*cluster) && required(e) && e.predicted<upper() &&
        (!best || std::tie(e.predicted,e.id)<std::tie(best->predicted,best->id)))best=&e;
    return best?std::optional<std::size_t>{best->id}:std::nullopt;
  }
  double pending_bound() const {
    double bound=std::numeric_limits<double>::infinity();
    for(const auto &e:entries_)if(required(e))bound=std::min(bound,std::max(0.,e.predicted-arrival_margin_));
    return bound;
  }
  double best_length() const {prune();return heap_.empty()?std::numeric_limits<double>::infinity():heap_.top().length;}
  std::optional<std::size_t> best(double maximum=std::numeric_limits<double>::infinity()) const {
    prune();if(heap_.empty())return std::nullopt;
    const double limit=std::min(maximum,heap_.top().length+tie_);
    std::vector<Route> tied;std::optional<Route> winner;
    while(!heap_.empty()) {
      prune();if(heap_.empty() || heap_.top().length>limit)break;
      auto item=heap_.top();heap_.pop();tied.push_back(item);
      if(!winner || item.cells>winner->cells || (item.cells==winner->cells &&
          std::tie(item.length,item.id)<std::tie(winner->length,winner->id)))winner=item;
    }
    for(const auto &item:tied)heap_.push(item);
    return winner?std::optional<std::size_t>{winner->id}:std::nullopt;
  }
  // First acceptable complete route does not wait for unchecked stations,
  // observer discovery, a 0.2m tie window, or a global optimality certificate.
  // The hard route/stance certificate is still checked at dispatch.
  std::optional<std::size_t> first_acceptable() const {
    if(!origin_)return std::nullopt;
    return best(upper()+epsilon_);
  }
  bool band_complete(double unknown_bound) const {
    return origin_ && !next() && unknown_bound>=lower_upper();
  }
  bool converged(double unknown_bound) const {
    const double length=best_length();
    return std::isfinite(length) && band_complete(unknown_bound) &&
        length+tie_<=lower_upper()+epsilon_;
  }
  bool exhausted(double unknown_bound) const {
    return !std::isfinite(unknown_bound) && !std::isfinite(pending_bound());
  }
  bool advance(double unknown_bound=std::numeric_limits<double>::infinity()) {
    if(!origin_ || !band_complete(unknown_bound))return false;
    double trigger=std::min(pending_bound(),unknown_bound);
    trigger=std::min(trigger,best_length()+tie_);
    if(!std::isfinite(trigger))return false;
    // Jump empty bands, retaining all paths. The bound uses the same arrival
    // circle as route admission rather than assuming exact center arrival.
    const double needed=std::ceil((trigger+arrival_margin_-*origin_)/width_)-1.;
    band_=std::max(band_+1,static_cast<std::size_t>(std::max(0.,needed)));
    return true;
  }
  double upper() const {return origin_?*origin_+(band_+1)*width_:0.;}
  double lower_upper() const {return std::max(0.,upper()-arrival_margin_);}
  std::size_t band() const {return band_;}
  const std::vector<Entry> &entries() const {return entries_;}
  bool cluster_resolved(std::uint64_t cluster) const {
    auto found=groups_.find(cluster);
    return found!=groups_.end() && found->second.winner.has_value() && !found->second.pending;
  }
 private:
  struct Route {double length;std::size_t cells,id,generation;std::uint64_t cluster;};
  struct Later {
    bool operator()(const Route &a,const Route &b) const {
      if(a.length!=b.length)return a.length>b.length;
      if(a.cells!=b.cells)return a.cells<b.cells;
      return a.id>b.id;
    }
  };
  struct Group {std::vector<std::size_t> entries;std::optional<std::size_t> winner,pending;std::size_t generation=0;};
  static auto rank(const Entry &e) {return std::make_tuple(e.station[0],e.station[1],e.id);}
  bool required(const Entry &e) const {
    if(e.checked)return false;
    const auto &g=groups_.at(e.cluster);
    return g.pending==e.id;
  }
  void refresh(std::uint64_t cluster) {
    auto &g=groups_.at(cluster);++g.generation;g.winner.reset();g.pending.reset();
    const Entry *first=nullptr;
    for(auto id:g.entries) {const auto &e=entry(id);
      if((!e.checked || (e.length && !e.partial)) && (!first || rank(e)<rank(*first)))first=&e;
    }
    if(first && first->checked) {
      g.winner=first->id;heap_.push({*first->length,first->cells,first->id,g.generation,cluster});
    } else if(first)g.pending=first->id;
    // Bound stale versions during long comparisons spanning many callbacks.
    if(heap_.size()>std::max<std::size_t>(32,groups_.size()*4)) {
      decltype(heap_) fresh;
      for(const auto &[owner,group]:groups_)if(group.winner) {
        const auto &e=entry(*group.winner);fresh.push({*e.length,e.cells,e.id,group.generation,owner});
      }
      heap_=std::move(fresh);
    }
  }
  void prune() const {
    while(!heap_.empty()) {
      const auto &r=heap_.top();const auto &g=groups_.at(r.cluster);
      if(g.generation==r.generation && g.winner==r.id)break;
      heap_.pop();
    }
  }
  Entry &entry(std::size_t id) {return entries_.at(indices_.at(id));}
  const Entry &entry(std::size_t id) const {return entries_.at(indices_.at(id));}
  double width_,tie_,arrival_margin_,epsilon_;
  std::optional<double> origin_;std::size_t band_=0;
  std::vector<Entry> entries_;std::map<std::size_t,std::size_t> indices_;
  std::map<std::uint64_t,Group> groups_;
  mutable std::priority_queue<Route,std::vector<Route>,Later> heap_;
};
}
