#pragma once
// Plain C++17 port of plan_env/grid_map.h.
//
// Upstream EGO started a full sensor mapping pipeline here. This project keeps a
// single timestamped map (rm_drone::LocalMap) and exposes it to the collision
// optimizer through this query interface; no second mapping pipeline exists.
// The resolution is supplied directly instead of read from a ROS node.
#include <functional>
#include <memory>
#include <utility>

#include <Eigen/Eigen>

class GridMap
{
public:
  using Ptr = std::shared_ptr<GridMap>;

  void initMap(double resolution) {resolution_ = resolution;}
  double getResolution() const {return resolution_;}
  void setQuery(std::function<bool(const Eigen::Vector3d &)> query) {query_ = std::move(query);}
  // Out-of-map or non-finite queries count as occupied, and an unset query
  // fails closed so a missing map can never look free.
  int getInflateOccupancy(const Eigen::Vector3d & point) const
  {
    return !point.allFinite() || !query_ || query_(point);
  }

private:
  double resolution_{0.1};
  std::function<bool(const Eigen::Vector3d &)> query_;
};
