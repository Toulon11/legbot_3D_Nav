#include "legbot_exploration/distance_band_selection.hpp"
#include "legbot_exploration/frontier_approach.hpp"
#include <cassert>
#include <limits>
#include <set>
using legbot_exploration::DistanceBandSelection;
const double inf=std::numeric_limits<double>::infinity();

int main() {
  {
    // Field regression: expanded bands survive callback-by-callback odometry
    // jitter. Otherwise each refresh restarts the same discovery scopes.
    DistanceBandSelection q(1.,.2,.15);
    q.offer(0,7.298,1);q.checked(0,12.05);q.offer(1,9.095,2);
    assert(q.advance() && q.band()==1);
    for(int callback=0;callback<20;++callback) {
      q.relocate(0,7.298+(callback%2?.001:-.001));
      q.relocate(1,9.095+(callback%2?.001:-.001));
      assert(q.band()==1 && q.next()==1);
    }
    q.checked(1,std::nullopt);
    assert(q.advance());const auto expanded=q.band();
    assert(q.first_acceptable()==0);
    q.relocate(0,7.299);q.checked(0,12.051);
    assert(q.band()==expanded && q.first_acceptable()==0);
    // Genuine movement explicitly starts nearby discovery again, while
    // retaining the previously planned routes for later revalidation.
    q.restart_bands();assert(q.band()==0 && !q.first_acceptable());
    assert(q.entries()[0].length==12.051);
  }
  {
    DistanceBandSelection q(1.,.2,.15);
    q.offer(0,1.,3,10,{0.,.5});q.offer(1,1.1,500,11,{0.,.3});
    assert(!q.first_acceptable());
    q.checked(0,1.95); // <=2m upper, although > old 1.85m bound minus tie.
    assert(q.first_acceptable()==0);
    assert(!q.converged(0.) && q.next()==1); // Unchecked/unknown cannot delay dispatch.
    q.checked(1,2.1); // Large cluster cannot promote a route beyond the cap.
    assert(q.best()==1 && q.first_acceptable()==0);
    q.retry(0);assert(!q.first_acceptable());
    assert(q.advance(inf)==false); // The outstanding nearby candidate still exists.
    q.checked(0,std::nullopt);assert(q.advance(inf));
    assert(q.first_acceptable()==1); // Expanded band reuses cached detour.
  }
  {
    DistanceBandSelection q;
    q.offer(0,1.,5,10,{0.,.4});q.offer(1,1.3,5,10,{0.,.8});q.offer(2,1.1,100,11);
    q.checked(0,std::nullopt);
    assert(q.next()==2 && q.next(10)==1); // Failed stance can advance its own saved cursor.
    q.checked(1,.5,true);assert(!q.first_acceptable()); // Partial is never fast-dispatched.
    q.checked(1,2.01);assert(!q.first_acceptable()); // Overlong remains backup.
    q.checked(2,1.9);assert(q.first_acceptable()==2);
  }
  for(const auto *reason:{"pct_partial_goal_known_obstacle","pct_partial_known_barrier",
                         "pct_partial_without_unknown_evidence","pct_partial_unknown_gap_insufficient"})
    assert(legbot_exploration::terminal_partial_frontier_failure(reason));
  assert(!legbot_exploration::terminal_partial_frontier_failure("pct_planning_timeout"));

  {
    // Reproduce the field starvation: four rejected prefix tasks used up
    // every review slice, leaving the fifth task permanently unexamined.
    legbot_exploration::DistanceBandDiscovery discovery;
    for(std::uint64_t cid=1;cid<=4;++cid)discovery.unavailable(0).insert(cid);
    assert(discovery.exclusions(1,{},{}).empty());
    assert(discovery.exclusions(2,{},{}).empty());
    std::vector<std::uint64_t> examined;
    for(int callback=0;callback<2;++callback) {
      auto excluded=discovery.exclusions(2,{},{});
      int checked=0;
      for(std::uint64_t cid=1;cid<=5 && checked<4;++cid)if(!excluded.count(cid)) {
        examined.push_back(cid);++checked;discovery.unavailable(2).insert(cid);
      }
    }
    assert((examined==std::vector<std::uint64_t>{1,2,3,4,5}));
    assert(discovery.exclusions(2,{7,8},{8}).count(7));
    assert(!discovery.exclusions(2,{7,8},{8}).count(8));
    discovery.unavailable(1).insert(2);
    assert(discovery.reopen(2));
    for(int phase=0;phase<3;++phase) {
      assert(!discovery.exclusions(phase,{},{}).count(2));
      // Reopening a failed search must not remove cached successful routes
      // from the comparison's independent 'compared' set.
      assert(discovery.exclusions(phase,{2},{}).count(2));
    }
    assert(!discovery.reopen(2));
    assert(discovery.exclusions(2,{},{}).count(1));
  }
  {
    // A one-expansion-per-callback budget never caps the total radius.
    DistanceBandSelection q;
    for(std::size_t id=0;id<32;++id)q.offer(id,1.+id,1);
    for(std::size_t callback=0;callback<32;++callback) {
      while(auto id=q.next())q.checked(*id,std::nullopt);
      if(!q.exhausted(inf))assert(q.advance());
    }
    assert(q.band()>=31 && q.exhausted(inf));
  }
  {
    // Near detour stays cached while an outer band finds the shorter route.
    DistanceBandSelection q;
    q.offer(0,1.,10);q.offer(1,1.6,20);q.offer(2,2.2,2);
    assert(q.upper()==2. && q.next()==0);
    q.checked(0,7.);q.checked(1,3.1);
    assert(q.best()==1 && !q.converged(inf));
    assert(!q.next());assert(q.advance());assert(q.upper()==3. && q.next()==2);
    q.checked(2,2.6);assert(q.best()==2 && q.converged(inf));
    assert(q.entries()[0].length==7.);
  }
  {
    // No route is dropped for being long. Jump empty bands until the bound
    // covers the retained route, without running native A* a second time.
    DistanceBandSelection q;q.offer(0,1.,8);q.checked(0,20.);
    assert(q.best()==0 && !q.converged(inf));assert(q.advance());
    assert(q.band()>1 && q.best()==0 && q.converged(inf));
  }
  {
    // Every near candidate must finish, even after a very short route exists.
    DistanceBandSelection q;q.offer(0,2.,5);q.checked(0,2.1);q.offer(1,2.9,3);
    assert(!q.converged(inf));assert(!q.advance());q.checked(1,std::nullopt);
    assert(!q.converged(2.8));assert(q.converged(3.));
  }
  {
    // The 0.2 m approximate-distance window is anchored at the true minimum.
    DistanceBandSelection q;
    q.offer(0,1.,2);q.offer(1,1.1,50);q.offer(2,1.2,500);
    q.checked(0,2.);q.checked(1,2.15);q.checked(2,2.3);
    assert(q.best_length()==2. && q.best()==1);
    assert(!q.converged(inf));q.advance();assert(q.converged(inf));
  }
  {
    DistanceBandSelection q;q.offer(0,1.,100);q.offer(1,1.2,2);
    q.checked(0,.4,true);q.checked(1,7.);
    assert(q.best()==1);
    q.checked(1,std::nullopt);assert(!q.best());
    assert(q.exhausted(inf) && !q.exhausted(0.));
  }
  {
    // A late nearby candidate invalidates the band completion certificate.
    DistanceBandSelection q;q.offer(0,1.,5);q.checked(0,1.5);
    q.offer(1,5.,500);assert(q.converged(inf));
    q.offer(2,.5,2);assert(!q.converged(inf) && q.next()==2);
  }
  {
    DistanceBandSelection q;q.offer(0,1.,1);q.checked(0,1.7);
    q.retry(0);assert(!q.best() && q.next()==0);
    q.checked(0,2.1);q.checked(0,3.2);assert(q.best_length()==3.2);
    q.relocate(0,.5);assert(q.upper()==1.5);
    bool rejected=false;
    try {DistanceBandSelection invalid(0.);}catch(const std::invalid_argument &){rejected=true;}
    assert(rejected);
  }
  {
    // The outer station can finish inside its arrival circle, and can still
    // win the 0.2 m tie. Account for both before stopping expansion.
    DistanceBandSelection q(1.,.2,.15);
    q.offer(0,1.,2);q.checked(0,1.8);q.offer(1,2.1,20);
    assert(q.lower_upper()==1.85 && !q.converged(inf));
    assert(q.advance() && q.next()==1);q.checked(1,1.95);
    assert(q.best()==1 && q.converged(inf));
  }
  {
    // Same cluster: center preference wins over a shorter route to its less
    // central station. A different cluster still competes by route length.
    DistanceBandSelection q;
    q.offer(0,1.,10,7,{0.,.5});q.offer(1,1.1,10,7,{0.,1.5});
    q.checked(1,1.1);assert(!q.best());
    q.checked(0,7.);assert(q.best()==0);
    q.offer(2,1.2,3,8,{0.,.6});q.checked(2,2.);
    assert(q.best()==2);
    q.retry(0);assert(q.best()==2 && !q.converged(inf));
    q.checked(0,std::nullopt);assert(q.best()==1);
  }
  {
    // Once a cluster has its closest reachable station, farther stations
    // need not be planned to certify this band.
    DistanceBandSelection q;
    q.offer(0,1.,10,7,{0.,.5});q.offer(1,1.1,10,7,{0.,1.5});
    q.checked(0,1.4);assert(!q.next() && q.converged(inf));
    assert(q.cluster_resolved(7));
    q.offer(2,1.2,10,7,{0.,.4});assert(!q.best() && q.next()==2);
    assert(!q.cluster_resolved(7));
    q.checked(2,1.5);assert(q.best()==2);
    assert(q.cluster_resolved(7));
  }
  {
    // One view is enough. A partial never settles the station search, and
    // other clusters / unresolved observer bounds still block global dispatch.
    DistanceBandSelection q;
    q.offer(0,1.,10,7,{0.,.5});q.checked(0,.6,true);
    assert(!q.cluster_resolved(7) && !q.best());
    q.retry(0);q.checked(0,1.2);
    assert(q.cluster_resolved(7) && !q.next() && q.best()==0);
    assert(!q.converged(0.) && q.converged(inf));
    q.offer(1,.9,12,8,{0.,.3});assert(q.next()==1);
    q.checked(1,1.);assert(q.best()==1);
  }
  {
    // Observer distance bound inside this band blocks both expansion and
    // dispatch, regardless of how many callbacks have elapsed.
    DistanceBandSelection q;q.offer(0,1.,5);q.checked(0,5.);
    for(int callback=0;callback<100;++callback) {
      assert(!q.band_complete(0.) && !q.converged(0.) && !q.advance(0.));
      assert(q.best()==0 && q.entries()[0].length==5.);
    }
  }
  {
    // Heap lazy invalidation must never revive an invalidated cached route.
    DistanceBandSelection q;
    q.offer(0,1.,3);q.offer(1,1.1,4);q.checked(1,3.);
    for(int revision=0;revision<1000;++revision) {
      q.checked(0,1.);assert(q.best()==0);
      q.retry(0);assert(q.best()==1);
    }
  }
}
