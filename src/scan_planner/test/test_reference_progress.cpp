#include <plan_manage/reference_progress.h>
#include <cassert>

int main() {
  scan_planner::ReferenceProgress progress;
  progress.reset({0.,0.,.32},{{1.,0.,.32},{1.,1.,.32},{0.,1.,.32},{0.,.1,.32}});
  // Endpoint is already inside the arrival circle, across the unfinished loop.
  for(int i=0;i<30;++i)progress.update({0.,0.,.32});
  assert(!progress.atEnd(.15));
  progress.update({1.,0.,.32});assert(!progress.atEnd(.15));
  progress.update({1.,1.,.32});assert(!progress.atEnd(.15));
  progress.update({0.,1.,.32});assert(!progress.atEnd(.15));
  progress.update({0.,.15,.32});assert(progress.atEnd(.15));
  progress.reset({0.,0.,.32});assert(progress.atEnd(.15));
  // Dense stair vertices are continuous progress, never stop requests.
  progress.reset({0.,0.,.32},{{.1,0.,.32},{.2,0.,.45},{.3,0.,.45},{.4,0.,.58}});
  progress.update({.1,0.,.32});assert(!progress.atEnd(.05));
  progress.update({.4,0.,.58});assert(progress.atEnd(.05));
}
