#ifndef CARTOGRAPHER_REINVENTED__POSE_GRAPH_HPP_
#define CARTOGRAPHER_REINVENTED__POSE_GRAPH_HPP_

#include <vector>
#include <cstddef>

namespace cartographer_reinvented
{

// One node per submap: the map-frame pose the submap was spawned at (or, for
// node 0, the origin). This is a "skeleton" back-end — see submap_manager.cpp
// for how a solved node pose is folded back into the live map->odom
// correction rather than used to retroactively move submap pixels (frozen
// submaps all share one fixed-size global grid today; see the plan doc for
// why that rules out per-submap relocation for now).
struct PoseGraphNode
{
    float x;
    float y;
    float theta;
};

// A relative-pose constraint: "node `to` is at (dx, dy, dtheta) in node
// `from`'s frame". Sequential edges come from the front-end's own odometry +
// scan-match estimate as each new submap spawns; loop-closure edges come from
// LoopClosureDetector matching the current scan against an old, frozen,
// non-adjacent submap. `information` is a scalar (isotropic) constraint
// weight — a real covariance isn't available from the current scan matcher
// (see occupancy_grid.cpp::localization(), which returns no residual/score),
// so a loop-closure edge is simply given a larger fixed weight than a
// sequential one, reflecting that a verified revisit is a stronger
// constraint than open-loop dead reckoning between two adjacent submaps.
struct PoseGraphEdge
{
    int from;
    int to;
    float dx;
    float dy;
    float dtheta;
    float information;
    bool is_loop_closure;
};

// Minimal dense 2D pose-graph solver. Hand-rolled with Eigen (no
// Ceres/g2o/GTSAM in this package), matching the existing project's
// from-scratch Gauss-Newton style in occupancy_grid.cpp. Node count stays
// small (tens of submaps per run at the current 100-scans-per-submap
// config), so a dense 3N x 3N solve per optimize() call is fine — no need
// for a sparse solver here.
class PoseGraph
{
public:
    PoseGraph() = default;

    // returns the new node's index
    int add_node(float x, float y, float theta);

    void add_edge(int from, int to, float dx, float dy, float dtheta,
                  float information, bool is_loop_closure);

    // Gauss-Newton over the whole graph. Node 0 is anchored (fixed) to
    // remove the 3-DOF global gauge freedom a pose graph has with no
    // absolute reference.
    void optimize(int max_iterations = 20);

    void get_node_pose(int index, float & x, float & y, float & theta) const;
    const std::vector<PoseGraphNode> & nodes() const { return nodes_; }
    const std::vector<PoseGraphEdge> & edges() const { return edges_; }
    size_t num_nodes() const { return nodes_.size(); }

private:
    std::vector<PoseGraphNode> nodes_;
    std::vector<PoseGraphEdge> edges_;
};

}  // namespace cartographer_reinvented

#endif  // CARTOGRAPHER_REINVENTED__POSE_GRAPH_HPP_
