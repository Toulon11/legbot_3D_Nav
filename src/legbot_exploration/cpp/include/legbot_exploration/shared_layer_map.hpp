#pragma once


#include "legbot_exploration/pct_backend.hpp"

#include <atomic>
#include <chrono>
#include <mutex>
#include <shared_mutex>
#include <unordered_set>

namespace legbot_exploration {

// A co-located map writer and layer planner share one map. The planner marks
// its short read phase before taking the lock so cloud callbacks drop frames
// instead of queuing stale scans behind A*.
struct SharedLayerMap {
  mutable std::shared_mutex mutex;
  std::shared_ptr<PctBackend> pct;
  double xy_resolution=.10;  // Set by the map node before either executor starts.
  double surface_noise_tolerance=.05, max_step_height=.16;
  std::atomic<unsigned> planning_active{0};
  std::atomic<std::uint64_t> dropped_planning{0};
  std::atomic<std::uint64_t> current_version{0};
  std::atomic<double> published_wall_seconds{0.0};
  std::atomic<double> last_sensor_wall_seconds{0.0};
  std::atomic<double> last_integration_wall_seconds{0.0};
  std::atomic<std::uint64_t> committed_version{0};
  std::atomic<bool> reader_waiting{false};
  std::atomic<bool> reader_turn_reserved{false};
  std::atomic<double> reader_yield_until{0.};
  std::atomic<double> last_planning_ms{0.0};
  std::atomic<double> last_read_wait_ms{0.0},last_read_commit_ms{0.0},last_read_phase_ms{0.0};
  std::atomic<const char *> writer_phase{"idle"};
  std::atomic<double> writer_started{0.};
  void writer_finished() {
    if(reader_waiting.exchange(false)) {
      reader_yield_until.store(
          std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count()+.25);
      reader_turn_reserved.store(true);
    }
  }
  bool defer_capture_for_reader(double now) const {
    return reader_turn_reserved.load() && now<reader_yield_until.load() &&
        committed_version.load()==current_version.load();
  }
};

// Lock-free progress metadata remains readable if a writer stalls in Python.
// It contains no map data and never grants access to uncommitted geometry.
class MapWriteProgress {
 public:
  MapWriteProgress(SharedLayerMap &map,const char *phase):map_(map) {
    map_.writer_started.store(std::chrono::duration<double>(
        std::chrono::steady_clock::now().time_since_epoch()).count());
    stage(phase);
  }
  void stage(const char *phase) {map_.writer_phase.store(phase);}
  ~MapWriteProgress() {map_.writer_phase.store("idle");}
 private:
  SharedLayerMap &map_;
};

// Only map writers commit evidence. Readers borrow a coherent ready map;
// control callbacks may yield immediately instead of waiting for a writer.
class LayerMapReadPhase {
 public:
  explicit LayerMapReadPhase(SharedLayerMap &map,bool nonblocking=false):map_(map) {
    // The controller can lend one coherent version through frontier choice
    // and A*. Backend helpers borrow that phase instead of recursively
    // acquiring the non-recursive shared_mutex or trying to commit a writer.
    if(held_.count(&map_)) {borrowed_=ready_=true;return;}
    started_=std::chrono::steady_clock::now();
    map_.planning_active.fetch_add(1);
    try {
      lock_=std::shared_lock<std::shared_mutex>(map_.mutex,std::defer_lock);
      if(nonblocking && !lock_.try_lock()) {
        failure_="writer_busy";
        map_.reader_waiting.store(true);map_.planning_active.fetch_sub(1);return;
      }
      if(!nonblocking)lock_.lock();
      if(nonblocking && map_.committed_version.load()!=map_.current_version.load()) {
        failure_="uncommitted_version";
        map_.reader_waiting.store(true);
        lock_.unlock();map_.planning_active.fetch_sub(1);return;
      }
      map_.last_read_wait_ms.store(std::chrono::duration<double,std::milli>(
          std::chrono::steady_clock::now()-started_).count());
      map_.last_read_commit_ms.store(0.);
      ready_=true;
      map_.reader_turn_reserved.store(false);
      map_.reader_waiting.store(false);
      held_.insert(&map_);
    } catch(...) {map_.planning_active.fetch_sub(1);throw;}
  }
  ~LayerMapReadPhase() {
    if(borrowed_ || !ready_)return;
    map_.last_read_phase_ms.store(std::chrono::duration<double,std::milli>(
        std::chrono::steady_clock::now()-started_).count());
    if(lock_.owns_lock())lock_.unlock();
    held_.erase(&map_);
    map_.planning_active.fetch_sub(1);
  }
  LayerMapReadPhase(const LayerMapReadPhase&)=delete;
  LayerMapReadPhase& operator=(const LayerMapReadPhase&)=delete;
  bool ready() const {return ready_;}
  const char *failure() const {return failure_;}
 private:
  SharedLayerMap &map_;
  std::chrono::steady_clock::time_point started_;
  std::shared_lock<std::shared_mutex> lock_;
  bool borrowed_=false,ready_=false;
  const char *failure_="none";
  inline static thread_local std::unordered_set<SharedLayerMap*> held_;
};

}  // namespace legbot_exploration
