#ifndef _PLANNER_MANAGER_H_
#define _PLANNER_MANAGER_H_

// Plain C++17 port of plan_manage/ego_planner/planner_manager.h.
// The ROS node, the node clock, the planning visualisation and the moving
// object predictor are removed. Configuration arrives through PlanParameters
// and BsplineOptimizerConfig, and every entry point takes the caller's
// monotonic timestamp instead of reading a clock.
#include <stdlib.h>

#include <bspline_opt/bspline_optimizer.h>
#include <bspline_opt/uniform_bspline.h>

#include <plan_env/grid_map.h>
#include <traj_utils/plan_container.hpp>

#include "tasks/ego/ego_log.hpp"

namespace ego_planner
{

  // Fast Planner Manager
  // Key algorithms of mapping and planning are called

  class EGOPlannerManager
  {
    // SECTION stable
  public:
    EGOPlannerManager();
    ~EGOPlannerManager();

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    /* main planning interface */
    bool reboundReplan(Eigen::Vector3d start_pt, Eigen::Vector3d start_vel, Eigen::Vector3d start_acc,
                       Eigen::Vector3d end_pt, Eigen::Vector3d end_vel, bool flag_polyInit, bool flag_randomPolyTraj,
                       double now_s);
    bool EmergencyStop(Eigen::Vector3d stop_pos, double now_s);
    bool planGlobalTraj(const Eigen::Vector3d &start_pos, const Eigen::Vector3d &start_vel, const Eigen::Vector3d &start_acc,
                        const Eigen::Vector3d &end_pos, const Eigen::Vector3d &end_vel, const Eigen::Vector3d &end_acc,
                        double now_s);
    bool planGlobalTrajWaypoints(const Eigen::Vector3d &start_pos, const Eigen::Vector3d &start_vel, const Eigen::Vector3d &start_acc,
                                 const std::vector<Eigen::Vector3d> &waypoints, const Eigen::Vector3d &end_vel, const Eigen::Vector3d &end_acc,
                                 double now_s);

    // Creates the grid query map, the A* pool and the optimizer. `grid_resolution`
    // is the resolution of the caller's occupancy query (the local map).
    void initPlanModules(const PlanParameters &params, const BsplineOptimizerConfig &optimizer_config,
                         double grid_resolution);

    void deliverTrajToOptimizer(void) { bspline_optimizer_->setSwarmTrajs(&swarm_trajs_buf_); };

    void setDroneIdtoOpt(void) { bspline_optimizer_->setDroneId(pp_.drone_id); }

    double getSwarmClearance(void) { return bspline_optimizer_->getSwarmClearance(); }

    bool checkCollision(int drone_id);


    PlanParameters pp_;
    LocalTrajData local_data_;
    GlobalTrajData global_data_;
    GridMap::Ptr grid_map_;
    SwarmTrajData swarm_trajs_buf_;

  private:
    /* main planning algorithms & modules */
    BsplineOptimizer::Ptr bspline_optimizer_;

    int continous_failures_count_{0};

    // Formerly function-local statics; members keep one manager self-contained
    // while preserving the upstream first-call / forced-polynomial behaviour.
    bool flag_first_call_{true};
    bool flag_force_polynomial_{false};
    int replan_count_{0};
    double sum_time_{0.0};
    int count_success_{0};

    void updateTrajInfo(const UniformBspline &position_traj, double time_now);

    void reparamBspline(UniformBspline &bspline, vector<Eigen::Vector3d> &start_end_derivative, double ratio, Eigen::MatrixXd &ctrl_pts, double &dt,
                        double &time_inc);

    bool refineTrajAlgo(UniformBspline &traj, vector<Eigen::Vector3d> &start_end_derivative, double ratio, double &ts, Eigen::MatrixXd &optimal_control_points);

    // !SECTION stable

    // SECTION developing

  public:
    typedef unique_ptr<EGOPlannerManager> Ptr;

    // !SECTION
  };
} // namespace ego_planner

#endif
