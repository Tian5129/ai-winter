/**
 * *********************************************************
 *
 * @file: msi_dstar_lite_planner.cpp
 * @brief: Implementation of MSI-D* Lite planner (Dynamic Obstacle Aware)
 * @author: Tian5129
 * @date: 2025-02-16
 * @version: 1.2
 *
 * --------------------------------------------------------
 *
 * ********************************************************
 */
#include "path_planner/graph_planner/msi_dstar_lite_planner.h"
#include <costmap_2d/cost_values.h> 
#include <costmap_2d/costmap_2d.h>

using namespace rmp::common::geometry;

namespace rmp {
namespace path_planner {

MSIDStarLitePathPlanner::MSIDStarLitePathPlanner(costmap_2d::Costmap2DROS* costmap_ros)
  : DStarLitePathPlanner(costmap_ros) {
    // 构造函数保持不变
    if (costmap_ros_) {
        costmap_ = costmap_ros_->getCostmap();
        curr_global_costmap_ = costmap_->getCharMap();
        nx_ = costmap_->getSizeInCellsX();
        ny_ = costmap_->getSizeInCellsY();
    }
}

MSIDStarLitePathPlanner::~MSIDStarLitePathPlanner() {
}

bool MSIDStarLitePathPlanner::isValid(int x, int y) {
    return (x >= 0 && x < nx_ && y >= 0 && y < ny_);
}

double MSIDStarLitePathPlanner::getDistToObstacle(int x, int y) {
    if (!isValid(x, y)) return 0.0;
    
    // 这里的逻辑完全保留你原来的，不做修改
    unsigned char cost = curr_global_costmap_[grid2Index(x, y)];
    
    // 增加对致命障碍物的判断，防止除零或逻辑错误
    if (cost == costmap_2d::LETHAL_OBSTACLE) return 0.0;
    if (cost == costmap_2d::NO_INFORMATION) return 999.0;

    double normalized_cost = static_cast<double>(cost);
    if (normalized_cost < 1) return rho_0_ + 1.0; 
    return (254.0 - normalized_cost) / 20.0; 
}

double MSIDStarLitePathPlanner::getApfCost(int x, int y) {
    // 逻辑保留你原来的
    double rho = getDistToObstacle(x, y);
    if (rho > 0 && rho < rho_0_) {
        double term1 = (1.0/rho) - (1.0/rho_0_);
        double term2 = 1.0 / std::pow(rho, 3);
        return k_rep_ * term1 * term2;
    }
    return 0.0;
}

double MSIDStarLitePathPlanner::getCost(LNodePtr n1, LNodePtr n2) {
    // 增加一步检查：如果 n2 已经是障碍物了（动态新增的），直接返回无穷大
    // 这样 D* 就会被迫绕路
    int idx = grid2Index(n2->x(), n2->y());
    if (curr_global_costmap_[idx] >= costmap_2d::INSCRIBED_INFLATED_OBSTACLE) {
        return std::numeric_limits<double>::max();
    }

    if (DStarLitePathPlanner::isCollision(n1, n2))
        return std::numeric_limits<double>::max();
    
    double euclidean = std::hypot(n1->x() - n2->x(), n1->y() - n2->y());
    double apf_cost = getApfCost(n2->x(), n2->y());
    
    return euclidean + (apf_cost * 0.1); 
}

bool MSIDStarLitePathPlanner::isNearObstacleCorner(const Point3d& pt) {
    int x = static_cast<int>(std::round(pt.x()));
    int y = static_cast<int>(std::round(pt.y()));

    for (int i = -1; i <= 1; ++i) {
        for (int j = -1; j <= 1; ++j) {
            int nx = x + i;
            int ny = y + j;
            if (isValid(nx, ny)) {
                int idx = grid2Index(nx, ny);
                if (curr_global_costmap_[idx] >= costmap_2d::INSCRIBED_INFLATED_OBSTACLE) {
                    return true;
                }
            }
        }
    }
    return false;
}

bool MSIDStarLitePathPlanner::isLineObstacleFree(const Point3d& p1, const Point3d& p2) {
    int x1 = static_cast<int>(std::round(p1.x()));
    int y1 = static_cast<int>(std::round(p1.y()));
    int x2 = static_cast<int>(std::round(p2.x()));
    int y2 = static_cast<int>(std::round(p2.y()));

    int dx = std::abs(x2 - x1);
    int dy = std::abs(y2 - y1);
    int sx = (x1 < x2) ? 1 : -1;
    int sy = (y1 < y2) ? 1 : -1;
    int err = dx - dy;
    int x = x1; int y = y1;

    while (true) {
        if (!isValid(x, y)) return false;
        int idx = grid2Index(x, y);
        if (curr_global_costmap_[idx] >= costmap_2d::INSCRIBED_INFLATED_OBSTACLE) {
            return false;
        }
        if (x == x2 && y == y2) break;
        int e2 = 2 * err;
        if (e2 > -dy) { err -= dy; x += sx; }
        if (e2 < dx) { err += dx; y += sy; }
    }
    return true;
}

Points3d MSIDStarLitePathPlanner::removeRedundantNodes(const Points3d& raw_path) {
    // 逻辑保留你原来的
    if (raw_path.size() <= 2) return raw_path;
    Points3d path_final;
    path_final.push_back(raw_path[0]);
    size_t idx = 0;

    while (idx < raw_path.size() - 1) {
        if (isNearObstacleCorner(raw_path[idx])) {
            idx++;
            if (idx < raw_path.size()) path_final.push_back(raw_path[idx]);
            continue;
        }
        bool found = false;
        for (size_t j = raw_path.size() - 1; j > idx + 1; --j) {
            if (isLineObstacleFree(raw_path[idx], raw_path[j])) {
                path_final.push_back(raw_path[j]);
                idx = j;
                found = true;
                break;
            }
        }
        if (!found) {
            idx++;
            if (idx < raw_path.size()) path_final.push_back(raw_path[idx]);
        }
    }
    return path_final;
}

Points3d MSIDStarLitePathPlanner::bezierSmooth(const Points3d& path) {
    if (path.size() < 3) return path;
    Points3d bezier_path;
    bezier_path.push_back(path[0]);

    for (size_t i = 0; i < path.size() - 1; ++i) {
        Point3d p0 = path[i];
        Point3d p3 = path[i+1];
        if (isNearObstacleCorner(p0) || isNearObstacleCorner(p3)) {
             bezier_path.push_back(p3);
             continue;
        }
        
        Point3d p1, p2;
        if (i == 0) {
            p1 = Point3d(p0.x() + (p3.x() - p0.x()) / 3.0, 
                         p0.y() + (p3.y() - p0.y()) / 3.0, 
                         0.0);
        } else {
            Point3d prev = path[i-1];
            p1 = Point3d(p0.x() + (p3.x() - prev.x()) / 6.0, 
                         p0.y() + (p3.y() - prev.y()) / 6.0, 
                         0.0);
        }
        
        if (i == path.size() - 2) {
            p2 = Point3d(p3.x() - (p3.x() - p0.x()) / 3.0, 
                         p3.y() - (p3.y() - p0.y()) / 3.0, 
                         0.0);
        } else {
            Point3d next = path[i+2];
            p2 = Point3d(p3.x() - (next.x() - p0.x()) / 6.0, 
                         p3.y() - (next.y() - p0.y()) / 6.0, 
                         0.0);
        }

        int steps = 20; 
        bool segment_legal = true;
        Points3d segment_points;
        for (int k = 1; k <= steps; ++k) {
            double t = (double)k / steps;
            double u = 1.0 - t;
            
            // 贝塞尔公式
            double px = u*u*u * p0.x() + 3*u*u*t * p1.x() + 3*u*t*t * p2.x() + t*t*t * p3.x();
            double py = u*u*u * p0.y() + 3*u*u*t * p1.y() + 3*u*t*t * p2.y() + t*t*t * p3.y();
            Point3d p(px, py, 0.0); 

            // 【修改点2】：平滑时的安全检查
            // 如果平滑出来的点撞到了新障碍物，必须放弃平滑！
            if (!isValid((int)px, (int)py) || 
                 curr_global_costmap_[grid2Index((int)px, (int)py)] >= costmap_2d::INSCRIBED_INFLATED_OBSTACLE) {
                segment_legal = false;
                break;
            }
            segment_points.push_back(p);
        }
        if (segment_legal) {
            bezier_path.insert(bezier_path.end(), segment_points.begin(), segment_points.end());
        } else {
            bezier_path.push_back(p3);
        }
    }
    return bezier_path;
}

bool MSIDStarLitePathPlanner::plan(const Point3d& start, const Point3d& goal,
                                   Points3d* path, Points3d* expand) {
    // 【修改点1 - 核心】：每次规划前，强制刷新地图指针！
    // 之前你撞上是因为这里没更新，算法拿着旧地图在跑。
    if (costmap_ros_) {
        costmap_ = costmap_ros_->getCostmap();
        curr_global_costmap_ = costmap_->getCharMap();
        nx_ = costmap_->getSizeInCellsX();
        ny_ = costmap_->getSizeInCellsY();
    }

    bool found = DStarLitePathPlanner::plan(start, goal, path, expand);
    
    // 如果规划失败，直接返回
    if (!found || path->empty()) return false;

    // 【修改点3】：最后一道防线
    // 检查��成的原始路径是否穿过了致命障碍物（因为D*有时候会用缓存的g值）
    // 如果穿过了，返回 false。这样 move_base 会停下来，重试。
    // 重试时，D* 会发现这个节点代价变无穷大，从而绕开。
    for (const auto& p : *path) {
        unsigned int gx, gy;
        if (costmap_->worldToMap(p.x(), p.y(), gx, gy)) {
            unsigned char cost = curr_global_costmap_[grid2Index(gx, gy)];
            // 如果路径点上有致命障碍物
            if (cost == costmap_2d::LETHAL_OBSTACLE || cost == costmap_2d::INSCRIBED_INFLATED_OBSTACLE) {
                // ROS_WARN("Path hits dynamic obstacle, rejecting...");
                return false; 
            }
        }
    }

    Points3d grid_path;
    for (const auto& p : *path) {
        unsigned int gx, gy;
        if (costmap_->worldToMap(p.x(), p.y(), gx, gy)) {
            grid_path.emplace_back(static_cast<double>(gx), static_cast<double>(gy), 0.0);
        }
    }

    Points3d optimized_path = removeRedundantNodes(grid_path);
    Points3d smoothed_grid_path = bezierSmooth(optimized_path);

    path->clear();
    for (const auto& p : smoothed_grid_path) {
        double wx, wy;
        costmap_->mapToWorld(static_cast<unsigned int>(p.x()), static_cast<unsigned int>(p.y()), wx, wy);
        path->emplace_back(wx, wy, 0.0);
    }
    return true;
}

}  // namespace path_planner
}  // namespace rmp
