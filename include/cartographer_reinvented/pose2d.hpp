#ifndef CARTOGRAPHER_REINVENTED__POSE2D_HPP_
#define CARTOGRAPHER_REINVENTED__POSE2D_HPP_

#include <cmath>

namespace cartographer_reinvented
{

// Minimal SE(2) pose composition/inversion, shared by SubmapManager (folding
// scan-match corrections into a persisted map->odom offset), PoseGraph
// (relative-pose edge residuals), and LoopClosureDetector (converting a
// matched pose back into an edge measurement).
struct Pose2D { float x; float y; float theta; };

inline Pose2D compose(const Pose2D & a, const Pose2D & b)
{
    float cos_a = std::cos(a.theta);
    float sin_a = std::sin(a.theta);

    return Pose2D{
        a.x + cos_a * b.x - sin_a * b.y,
        a.y + sin_a * b.x + cos_a * b.y,
        a.theta + b.theta
    };
}

inline Pose2D invert(const Pose2D & t)
{
    float cos_t = std::cos(t.theta);
    float sin_t = std::sin(t.theta);

    return Pose2D{
        -(cos_t * t.x + sin_t * t.y),
        -(-sin_t * t.x + cos_t * t.y),
        -t.theta
    };
}

}  // namespace cartographer_reinvented

#endif  // CARTOGRAPHER_REINVENTED__POSE2D_HPP_
