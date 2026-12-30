#include "rover_map_bridge/local_planner.hpp"
#include "rover_map_bridge/layers.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <nav2_core/planner_exceptions.hpp>
#include <nav2_smac_planner/smac_planner_2d.hpp>
#include <tf2/utils.hpp>

namespace rover_map_bridge {
using geometry_msgs::msg::PoseStamped;
using nav_msgs::msg::Path;
using msg::Snapshot;
using Steady = std::chrono::steady_clock;
using namespace std::chrono_literals;
namespace {
constexpr double horizon = .5;
constexpr double forward_limit = 2.;
constexpr double lateral_limit = 1.;
constexpr double spacing = .25;
constexpr double tolerance = .05;
constexpr double yaw_tolerance = M_PI/36.;
constexpr int max_legs = 12;
constexpr auto budget = 2s;

struct Point {
  double x, y;
  Point operator+(Point b) const { return {x+b.x, y+b.y}; }
  Point operator-(Point b) const { return {x-b.x, y-b.y}; }
  Point operator*(double scale) const { return {x*scale, y*scale}; }
  double length() const { return std::hypot(x,y); }
  double dot(Point b) const { return x*b.x+y*b.y; }
};

Point xy(const PoseStamped &pose) {
  return {pose.pose.position.x, pose.pose.position.y};
}

PoseStamped at(const PoseStamped &reference, Point point, double yaw) {
  PoseStamped pose;
  pose.header = reference.header;
  pose.pose.position.x = point.x;
  pose.pose.position.y = point.y;
  pose.pose.orientation.z = std::sin(yaw/2.);
  pose.pose.orientation.w = std::cos(yaw/2.);
  return pose;
}

struct Segment {
  Point origin, along, left;
  double length, yaw;
  Point atDistance(double s) const { return origin + along*s; }
  double lateral(Point p) const { return (p-origin).dot(left); }
};

std::optional<Segment> segmentOf(const Request &request) {
  const auto &path = request.nominal;
  if (request.segment_id.empty() || path.header.frame_id != "odom" || path.poses.size() < 2 ||
      !std::isfinite(request.progress_m) || request.progress_m < 0.) return {};
  const Point origin = xy(path.poses.front());
  const Point delta = xy(path.poses.back()) - origin;
  const double length = delta.length();
  if (!std::isfinite(length) || length <= 0. || request.progress_m >= length) return {};
  const Point forward = delta*(1./length);
  Segment segment{origin, forward, {-forward.y, forward.x}, length, std::atan2(delta.y,delta.x)};
  double previous = -1.;
  for (const auto &pose : path.poses) {
    const auto &q = pose.pose.orientation;
    const double s = (xy(pose)-origin).dot(forward);
    if (pose.header.frame_id != "odom" || !std::isfinite(s) || s <= previous ||
        std::abs(segment.lateral(xy(pose))) > 1e-6 || !std::isfinite(q.w) ||
        !std::isfinite(q.z) || q.x != 0. || q.y != 0. || std::abs(q.w*q.w+q.z*q.z-1.) > 1e-6 ||
        std::abs(std::remainder(tf2::getYaw(q)-segment.yaw, 2*M_PI)) > 1e-6) return {};
    previous = s;
  }
  return segment;
}

bool stopped(const Request &request, int64_t now) {
  const auto &v = request.velocity.twist;
  const auto &t = request.velocity.header.stamp;
  if (t.sec < 0 || t.nanosec >= 1000000000) return false;
  const auto stamp = int64_t(t.sec)*1000000000 + t.nanosec;
  return request.dwell_confirmed && request.velocity.header.frame_id == "base_link" &&
         stamp > 0 && stamp <= now && now-stamp <= 300000000 &&
         std::hypot(v.linear.x,v.linear.y,v.linear.z) <= .01 &&
         std::hypot(v.angular.x,v.angular.y,v.angular.z) <= .03;
}

bool usable(const Snapshot &map, const PoseStamped &pose, int64_t now) {
  return validSnapshot(map, now) && freshPose(pose, now) && map.width == 600 &&
         map.height == 600 && map.resolution == .02 &&
         std::abs(map.origin_x) < 1e6 && std::abs(map.origin_y) < 1e6;
}

// The farthest padded vertex bounds a pivot. Expanding by half a cell
// diagonal also covers any part of a blocked cell, including its corners.
struct Corridor {
  const Snapshot &map;
  double radius = 0.;
  double margin;
  std::vector<Point> obstacles;
  explicit Corridor(const Snapshot &snapshot) : map(snapshot) {
    for (const auto &p : map.padded_footprint) radius = std::max(radius, std::hypot(p.x,p.y));
    margin = radius + map.resolution/std::sqrt(2.);
    for (size_t i=0; i<map.cells.size(); ++i)
      if (map.cells[i] >= 253) obstacles.push_back(center(i));
  }
  Point center(size_t i) const {
    return {map.origin_x + (i%map.width+.5)*map.resolution,
            map.origin_y + (i/map.width+.5)*map.resolution};
  }
  double clearance(Point a, Point b) const {
    const Point d = b-a;
    const double squared = d.dot(d);
    double distance = std::min({std::min(a.x,b.x)-map.origin_x, std::min(a.y,b.y)-map.origin_y,
      map.origin_x+map.width*map.resolution-std::max(a.x,b.x),
      map.origin_y+map.height*map.resolution-std::max(a.y,b.y)});
    for (const auto obstacle : obstacles) {
      const double fraction = squared > 0. ? std::clamp((obstacle-a).dot(d)/squared,0.,1.) : 0.;
      distance = std::min(distance,(obstacle-a-d*fraction).length());
    }
    return distance - margin;
  }
  bool clear(Point a, Point b) const { return clearance(a,b) > 0.; }
  double gradedCost(Point a, Point b) const {
    const auto d = b-a;
    const int count = std::max(1,int(std::ceil(d.length()/map.resolution)));
    double sum = 0.;
    for (int i=0; i<count; ++i) {
      const auto p = a + d*((i+.5)/count);
      const int x = std::floor((p.x-map.origin_x)/map.resolution);
      const int y = std::floor((p.y-map.origin_y)/map.resolution);
      sum += map.cells.at(size_t(y)*map.width+x)/252.;
    }
    return sum*d.length()/count;
  }
};

// This grid is private to the search. Its mask never changes the snapshot
// or the controller's costmap. Keep the source's graded inflation costs.
std::vector<uint8_t> searchCosts(const Corridor &corridor, double tracking_margin) {
  const auto &map = corridor.map;
  auto cells = map.cells;
  // SmacPlanner2D's world coordinates can be offset from the centre of a
  // searched cell. Reserve a full cell in the search for this discretization.
  const double search_margin = corridor.margin + map.resolution + tracking_margin;
  const int extent = std::ceil(search_margin/map.resolution);
  std::vector<int> widths;
  for (int dy=-extent; dy<=extent; ++dy) {
    const double remaining = std::pow(search_margin/map.resolution,2) - dy*dy;
    widths.push_back(remaining < 0. ? -1 : int(std::sqrt(remaining)));
  }
  for (size_t i=0; i<map.cells.size(); ++i) {
    if (map.cells[i] < 253) continue;
    const int x = i%map.width, y = i/map.width;
    for (int dy=-extent; dy<=extent; ++dy) {
      const int half_width = widths[dy+extent];
      if (half_width < 0 || y+dy < 0 || y+dy >= int(map.height)) continue;
      const size_t row = size_t(y+dy)*map.width;
      std::fill(cells.begin()+row+std::max(0,x-half_width),
                cells.begin()+row+std::min(int(map.width),x+half_width+1),254);
    }
  }
  return cells;
}

void prepare(nav2_costmap_2d::Costmap2D &grid, const Corridor &corridor, const Segment &segment,
             const std::vector<uint8_t> &costs, double progress, double goal, int side) {
  auto *cells = grid.getCharMap();
  const double half_cell = corridor.map.resolution/std::sqrt(2.);
  for (size_t i=0; i<costs.size(); ++i) {
    const auto point = corridor.center(i);
    const double s = (point-segment.origin).dot(segment.along);
    const double lateral = segment.lateral(point);
    const bool outside = s < progress-tolerance || s > goal+half_cell ||
                         std::abs(lateral) > lateral_limit || side*lateral < -half_cell;
    cells[i] = outside ? 254 : costs[i];
  }
}

std::optional<Detour> validate(const Path &path, const Corridor &corridor, const Segment &segment,
                              const Request &request, const PoseStamped &goal, int side) {
  if (path.header.frame_id != "odom" || path.poses.size() < 2 || path.poses.size() > 500 ||
      (xy(path.poses.front())-xy(request.pose)).length() > corridor.map.resolution*1.5 ||
      (xy(path.poses.back())-xy(goal)).length() > corridor.map.resolution*1.5) return {};
  std::vector<Point> points;
  for (const auto &pose : path.poses) {
    const auto p = xy(pose);
    if (!std::isfinite(p.x) || !std::isfinite(p.y) ||
        std::abs(segment.lateral(p)) > lateral_limit || side*segment.lateral(p) < -.02) return {};
    points.push_back(p);
  }
  points.front() = xy(request.pose);
  points.back() = xy(goal);
  Detour result;
  result.clearance_m = std::numeric_limits<double>::infinity();
  result.side = side;
  result.rejoin = goal;
  double last_s = request.progress_m;
  for (size_t i=0; i+1<points.size();) {
    // Only shortcut across cells with a continuously clear swept footprint.
    size_t j = points.size()-1;
    const double required = corridor.map.resolution/2. + request.tracking_margin_m;
    while (j>i && corridor.clearance(points[i],points[j]) <= required) --j;
    if (j==i || result.legs.size() >= max_legs) return {};
    const Point delta = points[j]-points[i];
    const double s = (points[j]-segment.origin).dot(segment.along);
    if (s < last_s-1e-6 || delta.length() < 1e-6) return {};
    last_s = s;
    const double yaw = std::atan2(delta.y,delta.x);
    Path leg;
    leg.header = goal.header;
    const int intervals = std::ceil(delta.length()/.05);
    for (int n=0; n<=intervals; ++n)
      leg.poses.push_back(at(goal,points[i]+delta*(double(n)/intervals),yaw));
    result.legs.push_back(std::move(leg));
    result.length_m += delta.length();
    result.graded_cost_m += corridor.gradedCost(points[i],points[j]);
    result.lateral_m = std::max(result.lateral_m,std::abs(segment.lateral(points[j])));
    result.clearance_m = std::min(result.clearance_m,corridor.clearance(points[i],points[j]));
    i = j;
  }
  return result;
}

double score(const Detour &candidate) {
  return candidate.length_m + 2.*candidate.graded_cost_m;
}
}  // namespace

struct LocalPlanner::Impl {
  rclcpp::Clock::SharedPtr clock;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> working;
  nav2_smac_planner::SmacPlanner2D smac;
  std::mutex mutex;
  explicit Impl(rclcpp::Clock::SharedPtr source) : clock(std::move(source)) {
    if (!clock) throw std::invalid_argument("Missing planning clock");
    working = std::make_shared<nav2_costmap_2d::Costmap2DROS>("detour_working_grid");
    working->set_parameters({{"global_frame","odom"}, {"rolling_window",false},
      {"width",12},{"height",12},{"resolution",.02},{"plugins",std::vector<std::string>{}}});
    if (working->on_configure(working->get_current_state()) != nav2_util::CallbackReturn::SUCCESS)
      throw std::runtime_error("Cannot configure local planning grid");
    working->declare_parameter("detour.tolerance",0.);
    working->declare_parameter("detour.allow_unknown",false);
    working->declare_parameter("detour.downsample_costmap",false);
    working->declare_parameter("detour.smoother.max_iterations",0);
    working->declare_parameter("detour.max_planning_time",.15);
    working->declare_parameter("detour.max_iterations",30000);
    working->declare_parameter("detour.terminal_checking_interval",100);
    working->declare_parameter("detour.cost_travel_multiplier",2.);
    smac.configure(working,"detour",nullptr,working);
  }
  ~Impl() {
    smac.cleanup();
    working->on_cleanup(working->get_current_state());
  }
};

LocalPlanner::LocalPlanner(rclcpp::Clock::SharedPtr clock) : impl_(std::make_unique<Impl>(std::move(clock))) {}
LocalPlanner::~LocalPlanner() = default;

Detour LocalPlanner::plan(Snapshot::ConstSharedPtr map, const Request &request, const Current &current) {
  std::lock_guard lock(impl_->mutex);
  const auto started = Steady::now();
  Detour result;
  const auto segment = segmentOf(request);
  if (!map || !segment || !current || !std::isfinite(request.tracking_margin_m) ||
      request.tracking_margin_m < 0. || request.tracking_margin_m > lateral_limit ||
      !usable(*map,request.pose,impl_->clock->now().nanoseconds()) ||
      (xy(request.pose)-segment->atDistance(request.progress_m)).length() > tolerance) return result;
  result.segment_id = request.segment_id;
  result.epoch = map->epoch;
  result.generation = map->generation;
  result.start_m = request.progress_m;
  const auto cancelled = [&] {
    return Steady::now()-started >= budget || !usable(*map,request.pose,impl_->clock->now().nanoseconds()) ||
           !current(*map);
  };
  const auto expired = [&] {
    result.decision = Decision::expired;
    return result;
  };
  if (cancelled()) return expired();
  const Corridor corridor(*map);
  if (corridor.radius <= 0. || corridor.radius >= lateral_limit) return result;
  const auto start = xy(request.pose);
  const double limit = std::min(segment->length,request.progress_m+forward_limit);
  const double ahead = std::min(segment->length,request.progress_m+horizon);
  if (corridor.clear(start,segment->atDistance(ahead))) {
    if (cancelled()) return expired();
    result.decision = Decision::clear;
    return result;
  }
  if (!stopped(request,impl_->clock->now().nanoseconds())) {
    result.decision = Decision::stop;
    return result;
  }
  result.decision = Decision::blocked;
  if (!corridor.clear(start,start)) return cancelled() ? expired() : result;
  auto &grid = *impl_->working->getCostmap();
  grid.resizeMap(map->width,map->height,map->resolution,map->origin_x,map->origin_y);
  const auto costs = searchCosts(corridor,request.tracking_margin_m);
  for (int step=1; step<=int(forward_limit/spacing); ++step) {
    const double target = std::min(limit,request.progress_m+step*spacing);
    const auto point = segment->atDistance(target);
    const double resume = std::min(segment->length,target+horizon);
    if (cancelled()) return expired();
    if (corridor.clear(point,segment->atDistance(resume))) {
      const auto goal = at(request.pose,point,segment->yaw);
      std::optional<Detour> best;
      for (int side : {1,-1}) {
        prepare(grid,corridor,*segment,costs,request.progress_m,target,side);
        if (cancelled()) return expired();
        try {
          const auto path = impl_->smac.createPlan(request.pose,goal,cancelled);
          auto candidate = validate(path,corridor,*segment,request,goal,side);
          if (!candidate) {
            RCLCPP_DEBUG(impl_->working->get_logger(), "Rejected side %d, target %.3f, %zu samples",
                         side, target, path.poses.size());
          }
          if (candidate && (!best || score(*candidate) < score(*best)-1e-6 ||
              (std::abs(score(*candidate)-score(*best)) <= 1e-6 &&
               candidate->clearance_m > best->clearance_m))) best = std::move(candidate);
        } catch (const nav2_core::PlannerCancelled &) {
          return expired();
        } catch (const nav2_core::PlannerTimedOut &) {
          return expired();
        } catch (const nav2_core::PlannerException &error) {
          RCLCPP_DEBUG(impl_->working->get_logger(), "Side %d, target %.3f: %s", side, target, error.what());
          // A blocked side is not a reason to skip the other side.
        }
      }
      if (cancelled()) return expired();
      if (best) {
        best->decision = Decision::detour;
        best->segment_id = request.segment_id;
        best->epoch = map->epoch;
        best->generation = map->generation;
        best->start_m = request.progress_m;
        best->rejoin_m = target;
        best->resume_check = at(request.pose,segment->atDistance(resume),segment->yaw);
        return *best;
      }
    }
    if (target >= limit) break;
  }
  return cancelled() ? expired() : result;
}

bool LocalPlanner::revalidate(const Snapshot &map, const Detour &detour, size_t next_leg,
                             const PoseStamped &pose, const Current &current) const {
  if (!current || detour.decision != Decision::detour || map.epoch != detour.epoch ||
      map.generation < detour.generation || next_leg >= detour.legs.size() ||
      !usable(map,pose,impl_->clock->now().nanoseconds()) || !current(map)) return false;
  const Corridor corridor(map);
  Point start = xy(pose);
  for (size_t i=next_leg; i<detour.legs.size(); ++i) {
    const auto &leg = detour.legs[i];
    if (leg.poses.size() < 2) return false;
    const auto a = xy(leg.poses.front());
    const auto d = xy(leg.poses.back())-a;
    if (!(d.length() > 0.)) return false;
    const auto fraction = std::clamp((start-a).dot(d)/d.dot(d),0.,1.);
    if ((start-a-d*fraction).length() > tolerance ||
        !corridor.clear(start,xy(leg.poses.back()))) return false;
    start = xy(leg.poses.back());
  }
  return corridor.clear(start,xy(detour.resume_check)) &&
         usable(map,pose,impl_->clock->now().nanoseconds()) && current(map);
}

bool LocalPlanner::rejoined(const Snapshot &map, const Detour &detour, const Request &feedback,
                           const Current &current) const {
  const auto now = impl_->clock->now().nanoseconds();
  if (!current || detour.decision != Decision::detour || detour.segment_id != feedback.segment_id ||
      map.epoch != detour.epoch || map.generation < detour.generation ||
      !usable(map,feedback.pose,now) || !stopped(feedback,now) || !current(map)) return false;
  const Point p = xy(feedback.pose);
  return (p-xy(detour.rejoin)).length() <= tolerance &&
         std::abs(std::remainder(tf2::getYaw(feedback.pose.pose.orientation)-
                                tf2::getYaw(detour.rejoin.pose.orientation),2*M_PI)) <= yaw_tolerance &&
         Corridor(map).clear(p,xy(detour.resume_check)) && current(map);
}
}  // namespace rover_map_bridge
