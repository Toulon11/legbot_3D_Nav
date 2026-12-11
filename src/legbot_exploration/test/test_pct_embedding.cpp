#include "legbot_exploration/pct_backend.hpp"
#include "legbot_exploration/shared_layer_map.hpp"
#include <thread>
#include <algorithm>
#include <cassert>
#include <cmath>
#include <iostream>

namespace le=legbot_exploration;
int main(int argc,char **argv) {
  assert(argc==2 || argc==3);
  const bool cuda=argc==3;
  {
    // Exercise the complete C++ -> Python band-search -> native PCT path,
    // including score conversion, with real parking and visibility checks.
    le::PctBackend bands(argv[1],.32,100000,200000,
        "{\"resolution\":0.2,\"maturity_min_points\":1,\"robot_radius\":0.1,\"safety_margin\":0,"
        "\"traversability_kernel_size\":3,\"inflation_kernel_size\":1,\"floor_observation_band_search\":true}");
    std::vector<le::LayerPoint> room;
    for(int x=-9;x<=9;++x)for(int y=-9;y<=9;++y)if(x || y) {
      room.push_back({x*.2,y*.2,0.});room.push_back({x*.2,y*.2,2.8});
    }
    bands.append(room);bands.refresh(1);
    bool planned=false;
    le::FloorViewLimits limits{.15,2.,4.,.2};
    for(int batch=0;batch<8 && !planned;++batch) {
      // Zero travel filter deliberately exercises moving-station generation;
      // otherwise this small room can be observed from the current stance.
      auto candidates=bands.frontiers(1,{0.,-1.,.32},0.,std::nullopt,.2,std::nullopt,
          le::XY{0.,.08},false,std::nullopt,limits);
      assert(candidates.valid);
      for(const auto &cluster:candidates.clusters)if(cluster.band_search) {
        assert(!cluster.observations.empty());
        assert(cluster.observation_band_scores.size()==cluster.observations.size());
        for(const auto &ground:cluster.observations) {
          const auto route=bands.plan(1,{0.,-1.,.32},{ground[0],ground[1],ground[2]+.32},true);
          if(route.reason=="ok") {
            // A finite set of occluded views is retryable, not a permanent
            // physical wall. Verify the new failure code crosses the API.
            auto failure=bands.observation_task(1,"floor_view_occluded",cluster.id,
                {ground[0],ground[1],ground[2]+.32},0.,0.);
            assert(failure.ready && failure.floor_attempt!="blacklisted");
            planned=true;break;
          }
        }
      }
    }
    assert(planned);
  }
  {
    le::SharedLayerMap map;
    std::atomic<bool> writing{false},release{false};
    std::thread writer([&]{std::unique_lock<std::shared_mutex> lock(map.mutex);
      le::MapWriteProgress progress(map,"commit");
      writing=true;while(!release)std::this_thread::yield();});
    while(!writing)std::this_thread::yield();
    const auto begin=std::chrono::steady_clock::now();
    {le::LayerMapReadPhase reader(map,true);assert(!reader.ready());
      assert(std::string(reader.failure())=="writer_busy");}
    assert(std::string(map.writer_phase.load())=="commit" && map.writer_started>0.);
    assert(std::chrono::steady_clock::now()-begin<std::chrono::milliseconds(50));
    assert(map.planning_active==0);
    assert(map.reader_waiting);
    map.writer_finished();assert(!map.reader_waiting && map.reader_yield_until>0.);
    assert(map.reader_turn_reserved && map.defer_capture_for_reader(
        std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count()));
    release=true;writer.join();
    assert(std::string(map.writer_phase.load())=="idle");
    {le::LayerMapReadPhase reader(map,true);assert(reader.ready());
      assert(!map.reader_turn_reserved);
      le::LayerMapReadPhase borrowed(map,true);assert(borrowed.ready());}
    assert(map.planning_active==0 && map.last_read_commit_ms==0.);
    map.current_version=1;
    {le::LayerMapReadPhase reader(map,true);assert(!reader.ready());
      assert(std::string(reader.failure())=="uncommitted_version");}
    map.current_version=0;
    // A cancelled reader cannot freeze the map: its reservation is bounded.
    map.reader_turn_reserved=true;map.reader_yield_until=0.;
    assert(!map.defer_capture_for_reader(1.));
  }
  le::PctBackend backend(argv[1],0.32,100000,200000,
      cuda ? "{\"maturity_min_points\":1,\"compute_backend\":\"cuda\"}" : "{\"maturity_min_points\":1}");
  std::vector<le::LayerPoint> cloud;
  for(int i=-40;i<40;++i) for(int j=-40;j<40;++j) {
    cloud.push_back({i*0.05,j*0.05,0.0});
    cloud.push_back({i*0.05,j*0.05,1.5});
  }
  backend.append(cloud);
  // Map-timer refresh and planner read must address the same cached version.
  backend.refresh(1);
  auto result=backend.plan(1,{-0.5,0,0.32},{0.5,0,0.32});
  if(result.reason=="pct_backend_unavailable") {
    std::cerr << result.metadata << '\n';
    // A restricted test runner may hide the GPU. Library/API/geometry errors
    // still fail; only explicit CUDA driver availability failures may skip.
    const auto &error=backend.last_error();
    if(error.find("cudaErrorSystemDriverMismatch")!=std::string::npos ||
       error.find("cudaErrorInsufficientDriver")!=std::string::npos ||
       error.find("cudaErrorNoDevice")!=std::string::npos) return 77;
  }
  assert(result.reason=="ok" && !result.points.empty());
  if(cuda) {
    auto metadata=result.metadata;
    metadata.erase(std::remove(metadata.begin(),metadata.end(),' '),metadata.end());
    assert(metadata.find("\"cuda_ready\":true")!=std::string::npos);
    assert(metadata.find("\"requested\":\"cuda\"")!=std::string::npos);
    assert(metadata.find("\"cuda_batches\":0")==std::string::npos);
  }
  assert(result.start_safe && *result.start_safe && result.goal_safe && *result.goal_safe);
  for(const auto &point:result.points) assert(std::abs(point[2]-0.32)<1e-9);
  assert(backend.start_ready(1,{-0.5,0,0.32}));
  {
    std::vector<le::Point> dense;for(int i=0;i<=20;++i)dense.push_back({-.5+i*.05,0.,.32});
    le::PctReferencePreparationOptions cfg;cfg.budget_ms=1000.;std::string diagnostic;
    auto prepared=backend.prepare_reference(1,{-0.5,0.,.32},dense,std::nullopt,cfg,&diagnostic);
    assert(backend.last_error().empty());
    assert(prepared.front()==dense.front() && prepared.back()==dense.back() && prepared.size()<dense.size());
    std::cout<<"Prepared native PCT reference: "<<diagnostic<<'\n';
    std::vector<le::Point> zigzag{{-.5,0.,.32},{-.25,.10,.32},{0.,-.05,.32},{.25,.10,.32},{.5,0.,.32}};
    le::PctReferenceGeometryOptions geometry;geometry.budget_ms=1000.;
    const auto refined=backend.optimize_reference(1,zigzag.front(),zigzag,std::nullopt,geometry,&diagnostic);
    assert(backend.last_error().empty());
    assert(refined.size()==zigzag.size() && refined.front()==zigzag.front() && refined.back()==zigzag.back());
    for(std::size_t i=0;i<refined.size();++i) {
      assert(refined[i][2]==zigzag[i][2]);
      assert(std::hypot(refined[i][0]-zigzag[i][0],refined[i][1]-zigzag[i][1])<=geometry.max_offset+1e-7);
    }
    assert(diagnostic.find("\"accepted\": true")!=std::string::npos);
    std::cout<<"Refined native PCT reference: "<<diagnostic<<'\n';
  }

  const auto inspection=backend.inspect(1,{-0.5,0,0.32},true,1000,true,3.,.07,8,1000);
  if(!inspection.valid) std::cerr<<backend.last_error()<<'\n';
  assert(inspection.valid && !inspection.surfaces.empty() && !inspection.display.empty());
  assert(inspection.surfaces.size()%64==0 && inspection.returns.size()%16==0);
  assert(inspection.display.size()/64<=1000);
  assert(inspection.preview_state=="no_rising_surface" || inspection.preview_state=="no_usable_ascent_route");
  assert(!backend.observation_poses(1,{-0.5,0,0.32},{0.,0.,0.},{{0.5,0,0}}).empty());
  // A fixed, already observed tread can be a navigation stance without
  // pretending the sensor sees the near-filtered surface under itself.
  const le::Point stance{0.,0.,.32};
  const auto fixed=backend.observation_poses(1,{-.5,0.,.32},{0.,0.,0.},{{0.,0.,0.}},
      std::nullopt,std::nullopt,le::XY{0.,.04},stance,.15,0);
  assert(!fixed.empty() && fixed.front().stance==stance);
  assert(backend.observation_poses(1,{-.5,0.,.32},{0.,0.,0.},{{0.,0.,0.}},
      std::nullopt,std::nullopt,le::XY{1.5,.04},stance,.15,0).empty());
  const auto frontiers=backend.frontiers(1);
  assert(frontiers.valid && frontiers.version==1);
  assert(frontiers.frontier_cells>0 && !frontiers.clusters.empty());
  std::vector<std::uint64_t> compared_clusters;
  for(const auto &cluster:frontiers.clusters)compared_clusters.push_back(cluster.id);
  const auto excluded=backend.frontiers(1,{},0.,std::nullopt,0.,std::nullopt,std::nullopt,
      false,std::nullopt,std::nullopt,std::nullopt,false,compared_clusters);
  assert(excluded.valid && excluded.clusters.empty());
  // A temporary comparison filter must not remove map/frontier evidence.
  const auto offered_again=backend.frontiers(1);
  assert(offered_again.valid && offered_again.clusters.size()==frontiers.clusters.size());
  le::FloorViewLimits near_limits{.15,.2,.4,.1};near_limits.review_remaining=.2;
  const auto near_probe=backend.frontiers(1,{0.,0.,.32},.1,le::Point{1.,.5,.5},.1,
      std::nullopt,le::XY{0.,.08},false,std::nullopt,near_limits,std::nullopt,false,{},true);
  assert(near_probe.valid && backend.last_error().empty());
  bool observation_planned=false;
  for(const auto &c:frontiers.clusters) for(const auto &point:c.observations) {
    const le::Point body{point[0],point[1],point[2]+0.32};
    auto selected=backend.plan(1,{-0.5,0,0.32},body,true);
    if(selected.reason=="ok") {
      assert(std::abs(selected.points.back()[2]-body[2])<0.02);
      observation_planned=true;break;
    }
  }
  assert(observation_planned);
  // Immutable export can be rendered after the map has changed, with no
  // backend/Python access. Full and delta streams carry committed versions.
  auto snapshot=backend.capture_inspection(1);
  assert(snapshot);
  std::string update;
  auto native=le::PctBackend::render_inspection(*snapshot,1000,true,&update);
  assert(native.valid && native.surfaces.size()==inspection.surfaces.size());
  const auto sorted_rows=[](const auto &data) {
    std::vector<std::array<std::uint8_t,64>> rows(data.size()/64);
    for(std::size_t i=0;i<rows.size();++i)std::copy_n(data.data()+i*64,64,rows[i].begin());
    std::sort(rows.begin(),rows.end());return rows;
  };
  assert(sorted_rows(native.surfaces)==sorted_rows(inspection.surfaces));
  assert(update.find("\"version\":1")!=std::string::npos);
  le::PctInspectionCache publication_cache;
  auto full_view=publication_cache.apply(*snapshot,true);
  auto coverage_only=le::PctBackend::render_inspection(*full_view,1000,false,&update,true);
  assert(coverage_only.valid && coverage_only.surfaces.empty() && coverage_only.display.empty());
  assert(update.find("\"full\":true")!=std::string::npos);
  auto unchanged=backend.capture_inspection(1,false);
  auto unchanged_view=publication_cache.apply(*unchanged,false);
  assert(le::PctBackend::render_inspection(*unchanged_view,1000,false,&update).valid);
  assert(update.find("\"coverage\":[]")!=std::string::npos);
  auto delta=le::PctBackend::render_inspection(*unchanged,1000,false,&update);
  assert(delta.valid && delta.surfaces.empty() && update.find("\"coverage\":[]")!=std::string::npos);
  const auto records=backend.point_count();
  backend.append(cloud);
  assert(backend.point_count()==records && records<cloud.size());
  assert(backend.refresh(2));
  auto duplicate=backend.plan(2,{-0.5,0,0.32},{0.5,0,0.32});
  assert(duplicate.reason=="ok");
  assert(duplicate.metadata.find("unchanged_geometry")!=std::string::npos);
  std::vector<le::LayerPoint> obstacle;
  for(int k=1;k<25;++k) obstacle.push_back({0,0,k*0.05});
  backend.append(obstacle);
  assert(backend.refresh(3));
  const auto old_render=le::PctBackend::render_inspection(*snapshot,1000,true);
  assert(old_render.surfaces==native.surfaces && old_render.returns==native.returns);
  // Online export defers all historical buffer assembly until after the lock.
  auto changed_snapshot=backend.capture_inspection(3,false,true);
  assert(changed_snapshot);
  auto changed_view=publication_cache.apply(*changed_snapshot,true);
  auto changed_export=le::PctBackend::render_inspection(*changed_view,1000,true);
  auto changed_legacy=backend.inspect(3,{},true,1000,false,3.,.07,8,1000);
  assert(changed_export.valid && changed_legacy.valid);
  assert(sorted_rows(changed_export.surfaces)==sorted_rows(changed_legacy.surfaces));
  assert(le::PctBackend::render_inspection(*full_view,1000,true).surfaces==native.surfaces);
  assert(le::PctBackend::render_inspection(*full_view,1000,true).returns==native.returns);
  bool gap_detected=false;
  try {publication_cache.apply(*unchanged,false);}catch(const std::runtime_error &){gap_detected=true;}
  assert(gap_detected); // Coverage deltas may never be dropped like visual jobs.
  // Place the start inside the configured 0.35 m body + 0.05 m margin.
  auto unsafe=backend.plan(3,{-0.3,0,0.32},{0.5,0,0.32});
  assert(unsafe.reason=="pct_unsafe_start");
  assert(unsafe.start_safe && !*unsafe.start_safe);
  auto around=backend.plan(3,{-1,0,0.32},{1,0,0.32});
  assert(around.reason=="ok");
  assert(around.metadata.find("incremental_blocks")!=std::string::npos);
  {
    le::PctReferencePreparationOptions cfg;cfg.budget_ms=1000.;std::string diagnostic;
    const auto prepared=backend.prepare_reference(3,{-1.,0.,.32},around.points,std::nullopt,cfg,&diagnostic);
    assert(backend.last_error().empty());
    assert(prepared.front()==around.points.front() && prepared.back()==around.points.back());
    // The real native wall at (0,0) must not lose any nearby path vertices.
    for(const auto &point:around.points)if(std::hypot(point[0],point[1])<=.6)
      assert(std::find(prepared.begin(),prepared.end(),point)!=prepared.end());
    std::cout<<"Prepared native wall detour: "<<diagnostic<<'\n';
  }

  le::PctBackend raw(argv[1],0.32,100000,200000,"{\"maturity_min_points\":1}");
  std::vector<le::LayerPoint> noisy_floor;
  for(int i=-20;i<=20;++i) for(int j=-20;j<=20;++j)
    for(double z:{-.003,.004,1.5}) noisy_floor.push_back({i*.1,j*.1,z});
  raw.append(noisy_floor);
  const auto raw_check=raw.point_check(1,{0,0,.32});
  assert(raw_check.ready);
  assert(raw_check.metadata.find("ready")!=std::string::npos);
  auto on_raw=raw.plan(1,{-.8,0,.32},{.8,0,.32});
  assert(on_raw.reason=="ok" && !on_raw.points.empty());
  le::PctBackend heights(argv[1],0.32,100000,200000,"{\"maturity_min_points\":1}");
  std::vector<le::LayerPoint> floor_only;
  for(const auto &point:cloud)if(point.z==0.) {
    floor_only.push_back(point);
    floor_only.push_back({point.x,point.y,1.2});
  }
  heights.append(floor_only);
  assert(!heights.observation_task(1,"observe_height",0,{0.,0.,.32}).ready);
  std::vector<le::LayerPoint> upper_floor;
  for(int i=-5;i<=5;++i)for(int j=-5;j<=5;++j)
    for(double z:{1.46,3.})upper_floor.push_back({i*.1,j*.1,z});
  heights.append(upper_floor);
  const auto review=heights.observation_task(2,"observe_height",0,{0.,0.,1.78});
  assert(review.ready && review.metadata.find("new_measured_height")!=std::string::npos);
  assert(!heights.observation_task(2,"observe_height",0,{0.,0.,1.78}).ready);
  const auto still_high=heights.point_check(2,{0.,0.,1.78},false,std::nullopt,0.,false,std::nullopt,true);
  assert(still_high.ready && still_high.ground_z && std::abs(*still_high.ground_z-1.46)<1e-5);
  // The primary query can leave a passage without deleting its real support
  // or changing the physical A* route. An auxiliary append cannot replace Z.
  le::PctBackend radar(argv[1],.32,100000,200000,"{\"maturity_min_points\":1}");
  std::vector<le::LayerPoint> room;
  for(int x=-10;x<=10;++x)for(int y=-10;y<=10;++y)for(double z:{0.,1.5})
    room.push_back({x*.1,y*.1,z});
  radar.append(room,le::Point{0.,0.,.6},.32,{},.6);
  assert(radar.refresh(1));
  auto query=radar.frontiers(1,{0.,0.,.32});
  assert(query.valid && query.metadata.find("\"frontier_query_height\": 0.6")!=std::string::npos);
  radar.append({},le::Point{0.,0.,1.7},.32,{},1.7);
  assert(radar.refresh(2));
  radar.append({},le::Point{0.,0.,.3},.32);
  assert(radar.refresh(3));
  query=radar.frontiers(3,{0.,0.,.32});
  assert(query.valid && query.metadata.find("\"frontier_query_height\": 1.7")!=std::string::npos);
  const auto old_route=radar.plan(3,{-.4,0.,.32},{.4,0.,.32});
  assert(old_route.reason=="ok" && !old_route.points.empty());
  std::cout << "PASS embedded C++ -> interval online PCT -> native A* -> XYZ; exact primary radar query preserves physical routes\n";
}
