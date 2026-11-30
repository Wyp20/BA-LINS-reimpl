/*
 * BA-LINS: Frame-to-Frame Bundle Adjustment for LiDAR-Inertial Navigation
 * Built on FF-LINS (i2Nav Group, Wuhan University).
 */

#ifndef SAME_PLANE_ASSOCIATION_H
#define SAME_PLANE_ASSOCIATION_H

#include "lidar/pointcloud.h"

#include <Eigen/Geometry>
#include <memory>
#include <vector>

namespace lidar {

using Eigen::Vector3d;

// One same-plane observation in a keyframe (LiDAR / r-frame coordinates).
struct SamePlanePoint {
    size_t keyframe_index{0}; // index into LidarMap::keyframes()
    Vector3d point_lidar{Vector3d::Zero()};
    Vector3d velocity{Vector3d::Zero()};
    Vector3d omega{Vector3d::Zero()};
    double time_delay{0.0};
    double plane_thickness{0.0}; // Γ from 5-NN plane fit in that keyframe (r-frame)
};

// Multi-keyframe same-plane association for one source point in the latest keyframe.
struct SamePlaneAssociation {
    typedef std::shared_ptr<SamePlaneAssociation> Ptr;

    std::vector<SamePlanePoint> points; // includes latest keyframe point
    double adaptive_std{0.1};           // σ_Γ from eq. (14)
    // Plane fixed at association time (world frame). Re-fitting inside Evaluate
    // absorbs pose error into (n,d) and nullifies χ² / yaw constraints.
    Vector3d unit_normal{Vector3d::UnitZ()};
    double norm_inverse{0.0}; // d in nᵀp + d = 0
    bool valid{false};

    size_t size() const {
        return points.size();
    }
};

} // namespace lidar

#endif // SAME_PLANE_ASSOCIATION_H
