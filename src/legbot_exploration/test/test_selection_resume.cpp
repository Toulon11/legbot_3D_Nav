#include "legbot_exploration/selection_resume.hpp"
#include <cassert>
#include <cmath>
#include <iostream>

using legbot_exploration::pct_selection_resume_at;
int main() {
  // Replay the actual failure: a writer grants a 250 ms reader opportunity
  // between normal 1 Hz controller ticks. State publication used to cancel
  // the recovery's faster retry, so neither normal tick could catch it.
  auto due=pct_selection_resume_at("local_recovery_waiting","safe_destination_writer_busy",true,false,0.,.1);
  unsigned retries=0;bool read=false;
  for(double now=0.;now<.9;now+=.05)if(due && now+1e-7>=*due) {
    ++retries;
    if(now>=.3-1e-7 && now<.55) {read=true;due.reset();break;}
    due=pct_selection_resume_at("local_recovery_waiting","safe_destination_writer_busy",true,false,now,.1);
  }
  assert(read && retries==3);
  assert(pct_selection_resume_at("local_recovery_waiting","safe_destination_uncommitted_version",false,false,1.,.1));
  assert(!pct_selection_resume_at("local_recovery_waiting","safe_destination_map_stale",true,false,1.,.1));
  for(auto state:{"local_recovery_executing","waiting_for_scan_completion","scan_observation_running","paused"})
    assert(!pct_selection_resume_at(state,"",true,true,1.,.1));
  assert(pct_selection_resume_at("waiting_for_map_update","writer_busy",false,false,1.,.1));
  assert(pct_selection_resume_at("pct_local_search_pending","distance_band_continuation",true,false,1.,.1));
  assert(!pct_selection_resume_at("cross_layer_waiting_for_forward_route","",true,false,1.,.1));
  assert(pct_selection_resume_at("cross_layer_waiting_for_forward_route","",true,true,1.,.1));
  std::cout<<"PASS recovery retry survives state publication and catches the committed-map reader window\n";
}
