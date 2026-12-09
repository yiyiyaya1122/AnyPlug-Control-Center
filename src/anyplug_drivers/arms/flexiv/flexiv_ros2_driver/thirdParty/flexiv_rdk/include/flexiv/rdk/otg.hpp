/**
 * @file otg.hpp
 * @copyright Copyright (C) 2016-2025 Flexiv Ltd. All Rights Reserved.
 */

#ifndef FLEXIV_RDK_OTG_HPP_
#define FLEXIV_RDK_OTG_HPP_

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <stdexcept>
#include <string>

namespace cartesian_otg {

using Vector3d = Eigen::Vector3d;
using Vector6d = Eigen::Matrix<double, 6, 1>;
using Matrix3d = Eigen::Matrix3d;
using Quaterniond = Eigen::Quaterniond;

constexpr double kSmallNum = 1e-9;

struct Pose {
    Vector3d position;      ///< 3D position [x, y, z]
    Matrix3d rotation;      ///< 3x3 rotation matrix
    
    Pose() : position(Vector3d::Zero()), rotation(Matrix3d::Identity()) {}
    Pose(const Vector3d& pos, const Matrix3d& rot) : position(pos), rotation(rot) {}
    
    Quaterniond getQuat() const {
        return Quaterniond(rotation);
    }
};

class CartesianOTG {
public:
    CartesianOTG() = default;
    ~CartesianOTG() = default;
    
    void run(
        double dt,
        const Pose& currentPose,
        const Vector6d& currentTwist,
        const Pose& targetPose,
        const Vector6d& targetTwist,
        double maxLinearVel,
        double maxAngularVel,
        double maxLinearAcc,
        double maxAngularAcc,
        Pose& cmdPose,
        Vector6d& cmdTwist,
        Vector6d* cmdAcc = nullptr
    );
    
private:
    Matrix3d computeMagnusSeries(const Vector3d& acc, double t);
    
    double generateSaturationFactor(const Vector3d& vec, double maxMagnitude);
    
    static Matrix3d skewSymmetricMatrix(const Vector3d& v);
    static Quaterniond quaternionLogarithm(const Quaterniond& q);
    static Quaterniond quaternionExponential(const Quaterniond& q);
    static Quaterniond pureQuaternion(const Vector3d& v);
};

} // namespace cartesian_otg

#endif // FLEXIV_RDK_OTG_HPP_
