#include "cartographer_reinvented/pose_graph.hpp"
#include <cmath>
#include <eigen3/Eigen/Dense>

namespace cartographer_reinvented
{

namespace
{
    float wrap_angle(float a)
    {
        return std::atan2(std::sin(a), std::cos(a));
    }
}  // namespace

int PoseGraph::add_node(float x, float y, float theta)
{
    nodes_.push_back(PoseGraphNode{x, y, theta});
    return static_cast<int>(nodes_.size()) - 1;
}

void PoseGraph::add_edge(int from, int to, float dx, float dy, float dtheta,
                          float information, bool is_loop_closure)
{
    edges_.push_back(PoseGraphEdge{from, to, dx, dy, dtheta, information, is_loop_closure});
}

void PoseGraph::optimize(int max_iterations)
{
    const int n = static_cast<int>(nodes_.size());
    if (n < 2 || edges_.empty()) return;

    for (int iter = 0; iter < max_iterations; ++iter)
    {
        Eigen::MatrixXf H = Eigen::MatrixXf::Zero(3 * n, 3 * n);
        Eigen::VectorXf b = Eigen::VectorXf::Zero(3 * n);

        for (const auto & edge : edges_)
        {
            const PoseGraphNode & ni = nodes_[edge.from];
            const PoseGraphNode & nj = nodes_[edge.to];

            float c = std::cos(ni.theta);
            float s = std::sin(ni.theta);
            float ddx = nj.x - ni.x;
            float ddy = nj.y - ni.y;

            // predicted relative pose of `to` in `from`'s frame
            float pred_x     =  c * ddx + s * ddy;
            float pred_y     = -s * ddx + c * ddy;
            float pred_theta = wrap_angle(nj.theta - ni.theta);

            Eigen::Vector3f e;
            e(0) = edge.dx - pred_x;
            e(1) = edge.dy - pred_y;
            e(2) = wrap_angle(edge.dtheta - pred_theta);

            // Jacobian of the *predicted* relative pose h(x_i,x_j) w.r.t.
            // [x_i,y_i,theta_i, x_j,y_j,theta_j] — same convention as
            // occupancy_grid.cpp's gauss_newton_level (residual = target -
            // predicted, J = d(predicted)/dx, b = J^T*e, delta = H^-1*b,
            // x += delta), not the negated d(residual)/dx.
            Eigen::Matrix<float, 3, 6> J;
            J << -c, -s, -s * ddx + c * ddy,    c,  s,  0.0f,
                  s, -c, -c * ddx - s * ddy,   -s,  c,  0.0f,
                0.0f, 0.0f, -1.0f,             0.0f, 0.0f, 1.0f;

            float w = edge.information;
            Eigen::Matrix<float, 6, 6> Hij = J.transpose() * w * J;
            Eigen::Matrix<float, 6, 1> bij  = J.transpose() * w * e;

            int i3 = 3 * edge.from;
            int j3 = 3 * edge.to;

            H.block<3, 3>(i3, i3) += Hij.block<3, 3>(0, 0);
            H.block<3, 3>(i3, j3) += Hij.block<3, 3>(0, 3);
            H.block<3, 3>(j3, i3) += Hij.block<3, 3>(3, 0);
            H.block<3, 3>(j3, j3) += Hij.block<3, 3>(3, 3);

            b.segment<3>(i3) += bij.segment<3>(0);
            b.segment<3>(j3) += bij.segment<3>(3);
        }

        H += 1e-3f * Eigen::MatrixXf::Identity(3 * n, 3 * n);  // LM-style damping

        // Anchor node 0: fix its delta to zero (removes the pose graph's
        // 3-DOF global gauge freedom) by isolating its block in the system.
        H.block(0, 0, 3, 3 * n).setZero();
        H.block(0, 0, 3 * n, 3).setZero();
        H.block(0, 0, 3, 3) = Eigen::Matrix3f::Identity();
        b.segment<3>(0).setZero();

        Eigen::VectorXf delta = H.ldlt().solve(b);
        if (!delta.allFinite()) break;

        for (int i = 0; i < n; ++i)
        {
            nodes_[i].x     += delta(3 * i);
            nodes_[i].y     += delta(3 * i + 1);
            nodes_[i].theta  = wrap_angle(nodes_[i].theta + delta(3 * i + 2));
        }

        if (delta.norm() < 1e-4f) break;
    }
}

void PoseGraph::get_node_pose(int index, float & x, float & y, float & theta) const
{
    const PoseGraphNode & node = nodes_[index];
    x = node.x;
    y = node.y;
    theta = node.theta;
}

}  // namespace cartographer_reinvented
