#include "grid_visualizer_pkg/target_selection.hpp"
#include <cassert>
using namespace grid_visualizer_pkg;
void test_cow_search_proximity_penalty() {
  TargetSettings settings;
  const SearchPoint cow_goal{10,20};
  auto multiplier=[&](double separation) {
    const auto penalty=cow_search_penalty(cow_goal,SearchPoint{10+separation,20},settings);
    assert(penalty.separation_m && std::abs(*penalty.separation_m-separation)<1e-12);
    return penalty.multiplier;
  };
  assert(std::abs(multiplier(0)-.05)<1e-12);
  assert(std::abs(multiplier(3)-.05)<1e-12);
  assert(std::abs(multiplier(4)-.525)<1e-12);
  assert(multiplier(5)==1 && multiplier(100)==1);
  double previous=0;
  for(int i=0;i<=600;++i) {
    const double current=multiplier(i*.01);
    assert(current>=previous && current>=0 && current<=1);
    previous=current;
  }
  assert(std::abs(multiplier(3.00001)-multiplier(3))<1e-9);
  assert(std::abs(multiplier(4.99999)-multiplier(5))<1e-9);
  const auto missing=cow_search_penalty(cow_goal,std::nullopt,settings);
  assert(missing.multiplier==1 && !missing.separation_m);
  settings.cow_search_penalty_max=0;settings.validate();
  assert(multiplier(0)==1 && multiplier(4)==1);
  settings.cow_search_penalty_inner_m=1;settings.cow_search_penalty_outer_m=2;
  settings.cow_search_penalty_max=.8;settings.validate();
  assert(std::abs(multiplier(1.5)-.6)<1e-12);
  settings.cow_search_penalty_max=1;settings.validate();assert(multiplier(0)==0);
  for(int invalid=0;invalid<6;++invalid) {
    auto bad=TargetSettings{};
    if(invalid==0) {bad.cow_search_penalty_inner_m=-1;}
    if(invalid==1) {bad.cow_search_penalty_outer_m=bad.cow_search_penalty_inner_m;}
    if(invalid==2) {bad.cow_search_penalty_max=-.1;}
    if(invalid==3) {bad.cow_search_penalty_max=1.1;}
    if(invalid==4) {bad.cow_search_penalty_outer_m=std::numeric_limits<double>::infinity();}
    if(invalid==5) {bad.cow_search_penalty_max=std::numeric_limits<double>::quiet_NaN();}
    bool rejected=false;try {bad.validate();} catch(const std::invalid_argument&) {rejected=true;}
    assert(rejected);
  }
  NavigationTarget search,cow;search.search=true;search.score=.6;
  cow.score=.8*CowSearchPenalty{.05,std::nullopt}.multiplier;
  assert(select_target({search,cow},cow,.2)==0);
  // Only the scores changed: a high cow score can still win, with the same 20% margin.
  cow.score=100*.05;assert(select_target({search,cow},search,.2)==1);
  cow.score=.71;assert(select_target({search,cow},search,.2)==0);
  cow.score=.73;assert(select_target({search,cow},search,.2)==1);
}
int main() {
  test_cow_search_proximity_penalty();
  TargetSettings settings;settings.validate();
  NavigationTarget search,cow;search.search=true;search.patch=1;search.travel=10;
  cow.identity={10,0};cow.position={14,0};cow.travel=10;
  auto score=[&](NavigationTarget& t,double remaining=0,std::vector<SearchPoint> group={}) {
    score_target(t,t.search ? .6 : .4,remaining,group,settings);
  };
  auto cow_focus=task_camera_focus(cow);
  assert(cow_focus && cow_focus->x==10 && cow_focus->y==0); // not push position (14,0)
  search.look_at={7,-19};
  auto search_focus=task_camera_focus(search);
  assert(search_focus && search_focus->x==7 && search_focus->y==-19);
  assert(!task_camera_focus(std::nullopt));
  score(search);score(cow);
  assert(select_target({search,cow},{},.2)==0);
  score(cow,20);assert(select_target({search,cow},{},.2)==1);
  double maximum=cow.score;score(cow,200);assert(cow.score==maximum);
  score(cow,20,{{10,0},{11,0},{9,0},{10,1},{10,-1},{11,1},{9,-1}});
  assert(cow.group==1 && cow.score>maximum);
  cow.travel=100;score(cow,20);assert(select_target({search,cow},{},.2)==0);
  cow.travel=10;cow.peers=20;score(cow,20);assert(select_target({search,cow},{},.2)==0);
  assert(peer_cost({0,0},{{1,0}},.5,SearchSelectionSettings{})==16);
  assert(peer_cost({0,0},{},.5,SearchSelectionSettings{})==0);
  search.wall=2;score(search);double wall_score=search.score;
  search.wall=0;score(search);assert(search.score>wall_score);
  cow.peers=0;score(cow);cow.score=search.score*1.19;
  assert(select_target({search,cow},search,.2)==0);
  cow.score=search.score*1.21;assert(select_target({search,cow},search,.2)==1);
  NavigationTarget moved=cow;moved.identity.x+=.5;moved.position.x+=.5;
  search.score=moved.score*1.1;
  assert(select_target({search,moved},cow,.2)==1);
  assert(select_target({search},cow,.2)==0);
  assert(select_target({},cow,.2)==-1);
  search.score=0;assert(select_target({search},{},.2)==-1);
  cow.travel=std::numeric_limits<double>::infinity();score(cow,20);
  assert(cow.score==0);
  cow.travel=0;score_target(cow,0,20,{},settings);assert(cow.score==0);
  search.score=1;cow.score=1;assert(select_target({search,cow},{},.2)==0);
  settings.group_radius=0;
  bool rejected=false;try {settings.validate();} catch(const std::invalid_argument&) {rejected=true;}
  assert(rejected);
  SearchCoverage coverage(-10,-10,20,20,.5);
  auto blocked=[](SearchPoint p) {return std::abs(p.x)<.5;};
  auto costs=coverage.travel_costs({-5,0},blocked);
  assert(std::isfinite(costs[coverage.index({-4,0})]));
  assert(!std::isfinite(costs[coverage.index({5,0})]));
  auto views=coverage.views({-5,0},{},blocked,2,10,2.09,12,{},SearchSelectionSettings{},nullptr,&costs);
  for(auto view:views) {assert(std::isfinite(costs[coverage.index(view.position)]));}
}
