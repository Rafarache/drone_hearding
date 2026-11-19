#pragma once
#include "grid_visualizer_pkg/search_coverage.hpp"
#include <optional>

namespace grid_visualizer_pkg {
struct TargetSettings {
  double goal_weight{1}, goal_range{20}, group_weight{1}, group_radius{5}, group_cap{4};
  double switch_margin{.2};
  double cow_search_penalty_inner_m{3}, cow_search_penalty_outer_m{5}, cow_search_penalty_max{.95};
  void validate() const {
    for (double v : {goal_weight, group_weight, switch_margin}) {
      if (!std::isfinite(v) || v<0) {throw std::invalid_argument("Invalid target weight");}
    }
    if(!std::isfinite(cow_search_penalty_inner_m) || cow_search_penalty_inner_m<0 ||
      !std::isfinite(cow_search_penalty_outer_m) || cow_search_penalty_outer_m<=cow_search_penalty_inner_m ||
      !std::isfinite(cow_search_penalty_max) || cow_search_penalty_max<0 || cow_search_penalty_max>1) {
      throw std::invalid_argument("Invalid cow/search proximity penalty");
    }
    for (double v : {goal_range, group_radius, group_cap}) {
      if (!std::isfinite(v) || v<=0) {throw std::invalid_argument("Invalid target range");}
    }
  }
};
struct NavigationTarget {
  SearchPoint position{}, identity{}, look_at{};
  bool search{false};
  int patch{-1};
  double score{0}, travel{0}, peers{0}, wall{0}, goal{0}, group{0};
  double original_score{0}, proximity_multiplier{1};
  std::optional<double> search_distance_m;

};
struct CowSearchPenalty {
  double multiplier{1};
  std::optional<double> separation_m;
};
inline CowSearchPenalty cow_search_penalty(SearchPoint cow_goal,
  const std::optional<SearchPoint>& search_viewpoint, const TargetSettings& settings) {
  if(!search_viewpoint) {return {};}
  const double separation=distance(cow_goal,*search_viewpoint);
  const double x=std::clamp((separation-settings.cow_search_penalty_inner_m)/
    (settings.cow_search_penalty_outer_m-settings.cow_search_penalty_inner_m),0.0,1.0);
  const double smooth=x*x*(3-2*x);
  return {1-settings.cow_search_penalty_max*(1-smooth),separation};
}
// The camera looks at the subject, never at the behind-cow pushing position.
inline std::optional<SearchPoint> task_camera_focus(const std::optional<NavigationTarget>& target) {
  if(!target) {return std::nullopt;}
  return target->search ? target->look_at : target->identity;
}
inline bool same_target(const NavigationTarget& a,const NavigationTarget& b,double radius=2) {
  return a.search==b.search && (a.search ? a.patch==b.patch : distance(a.identity,b.identity)<=radius);
}
inline double peer_cost(SearchPoint p,const std::vector<SearchPoint>& peers,
  double cell,const SearchSelectionSettings& settings) {
  double cost=0;
  for(auto peer:peers) {cost+=settings.peer_weight*std::max(0.0,settings.peer_radius_cells-distance(p,peer)/cell);}
  return cost;
}
inline void score_target(NavigationTarget& t,double weight,double goal_remaining,
  const std::vector<SearchPoint>& eligible_cows,const TargetSettings& settings) {
  t.goal=t.search ? 0 : settings.goal_weight*std::clamp(goal_remaining/settings.goal_range,0.0,1.0);
  double neighbors=0;
  if(!t.search) {for(auto cow:eligible_cows) {
    const double d=distance(t.identity,cow);
    if(d>1e-9) {neighbors+=std::max(0.0,1-d/settings.group_radius);}
  }}
  t.group=t.search ? 0 : settings.group_weight*std::min(1.0,neighbors/settings.group_cap);
  t.score=std::isfinite(t.travel) && t.travel>=0 ?
    weight*(1+t.goal+t.group)/(1+t.travel+t.peers+t.wall) : 0;
  t.original_score=t.score;t.proximity_multiplier=1;t.search_distance_m.reset();
}
// Input order supplies deterministic heading/coordinate tie breaking.
inline int select_target(const std::vector<NavigationTarget>& targets,
  const std::optional<NavigationTarget>& previous,double margin,double association=2) {
  int best=-1, retained=-1;
  double nearest=association;
  for(int i=0;i<static_cast<int>(targets.size());++i) {
    const auto& t=targets[i];
    if(!std::isfinite(t.score) || t.score<=0) {continue;}
    if(best<0 || t.score>targets[best].score+1e-12) {best=i;}
    if(previous && same_target(t,*previous,association)) {
      const double d=distance(t.identity,previous->identity);
      if(retained<0 || d<nearest) {retained=i;nearest=d;}
    }
  }
  if(retained>=0 && targets[best].score<=targets[retained].score*(1+margin)+1e-12) {return retained;}
  return best;
}
}
