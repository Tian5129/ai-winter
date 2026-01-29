/**
 * *********************************************************
 *
 * @file: msi_dstar_lite_planner.h
 * @brief: Contains the MSI-D* Lite planner class
 * @author: Tian5129
 * @date: 2025-02-16
 * @version: 1.0
 *
 * --------------------------------------------------------
 *
 * ********************************************************
 */
#ifndef RMP_PATH_PLANNER_GRAPH_PLANNER_MSI_DSTAR_LITE_H_
#define RMP_PATH_PLANNER_GRAPH_PLANNER_MSI_DSTAR_LITE_H_

#include <vector>
#include <cmath>
#include <algorithm>
#include "path_planner/graph_planner/dstar_lite_planner.h"

namespace rmp {
namespace path_planner {

/**
 * @brief Multi-Strategy Improved D* Lite Planner
 */
class MSIDStarLitePathPlanner : public DStarLitePathPlanner {
public:
  /**
   * @brief Construct a new object
   * @param costmap_ros the environment for path planning
   */
  MSIDStarLitePathPlanner(costmap_2d::Costmap2DROS* costmap_ros);
  ~MSIDStarLitePathPlanner();

  /**
   * @brief Override plan method to include post-processing
   */
  bool plan(const common::geometry::Point3d& start, const common::geometry::Point3d& goal,
            common::geometry::Points3d* path, common::geometry::Points3d* expand) override;

  /**
   * @brief Override getCost to include APF repulsive force
   */
  double getCost(LNodePtr n1, LNodePtr n2) override;

private:
  // --- APF Parameters ---
  double k_rep_ = 200.0;
  double rho_0_ = 12.0; 
  

  
  // --- Helper Methods ---

  /**
   * @brief Calculates APF repulsive cost for a node
   */
  double getApfCost(int x, int y);

  /**
   * @brief Check if a straight line between p1 and p2 is collision free
   */
  bool isLineObstacleFree(const common::geometry::Point3d& p1, const common::geometry::Point3d& p2);

  /**
   * @brief Check if a point is near an obstacle corner
   */
  bool isNearObstacleCorner(const common::geometry::Point3d& pt);

  /**
   * @brief Remove redundant nodes from the path
   */
  common::geometry::Points3d removeRedundantNodes(const common::geometry::Points3d& raw_path);

  /**
   * @brief Smooth the path using 3rd Order Bezier curves
   */
  common::geometry::Points3d bezierSmooth(const common::geometry::Points3d& path);

  /**
   * @brief Calculate closest obstacle distance proxy
   */
  double getDistToObstacle(int x, int y);
  
  bool isValid(int x, int y);
};

}  // namespace path_planner
}  // namespace rmp
#endif
