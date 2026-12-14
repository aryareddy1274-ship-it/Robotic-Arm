
#include "Robot.h"
#include <cmath>

Robot::Robot(double l1, double l2, double l3)
{
    linkLengths = {l1, l2, l3};

    // Initially, all joints are at zero degrees
    jointAngles = {0.0, 0.0, 0.0};
}

void Robot::setJointAngles(double q1, double q2, double q3)
{
    jointAngles = {q1, q2, q3};
}

std::array<Eigen::Vector3d, 4> Robot::getJointPositions() const
{
    std::array<Eigen::Vector3d, 4> positions;

    Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();

    // Base position
    positions[0] = Eigen::Vector3d(0, 0, 0);

    for (int i = 0; i < 3; i++)
    {
        double angle = jointAngles[i];
        double length = linkLengths[i];

        double c = std::cos(angle);
        double s = std::sin(angle);

        Eigen::Matrix4d linkTransform;

        linkTransform << c, -s, 0, length * c,
            s, c, 0, length * s,
            0, 0, 1, 0,
            0, 0, 0, 1;

        transform = transform * linkTransform;

        positions[i + 1] = transform.block<3, 1>(0, 3);
    }

    return positions;
}

Eigen::Vector3d Robot::getEndEffectorPosition() const
{
    return getJointPositions()[3];
}

IKResult Robot::solveIK(double x, double y) const
{
    // Temporarily combine links 2 and 3.
    double L1 = linkLengths[0];
    double L2 = linkLengths[1] + linkLengths[2];

    double rSquared = x * x + y * y;

    double cosQ2 =
        (rSquared - L1 * L1 - L2 * L2) /
        (2.0 * L1 * L2);

    // Check whether the target is reachable.
    if (cosQ2 < -1.0 || cosQ2 > 1.0)
    {
        return {false, 0.0, 0.0};
    }

    // Elbow-down solution.
    double q2 = std::acos(cosQ2);

    double q1 =
        std::atan2(y, x) -
        std::atan2(
            L2 * std::sin(q2),
            L1 + L2 * std::cos(q2));

    return {true, q1, q2};
}

SpatialRobot::SpatialRobot()
{
    links = {{{0.0, M_PI / 2.0, 1.05, 0.0},
              {0.90, 0.0, 0.0, 0.0},
              {0.75, 0.0, 0.0, 0.0},
              {0.0, M_PI / 2.0, 0.60, 0.0},
              {0.0, -M_PI / 2.0, 0.0, 0.0},
              {0.0, 0.0, 0.30, 0.0}}};

    jointAngles.fill(0.0);
}

void SpatialRobot::setJointAngles(const std::array<double, 6> &angles)
{
    jointAngles = angles;
}

const std::array<double, 6> &SpatialRobot::getJointAngles() const
{
    return jointAngles;
}

Eigen::Matrix4d SpatialRobot::getDHTransform(int jointIndex) const
{
    const DHLink &link = links[jointIndex];

    double theta = jointAngles[jointIndex] + link.thetaOffset;

    double ct = std::cos(theta);
    double st = std::sin(theta);
    double ca = std::cos(link.alpha);
    double sa = std::sin(link.alpha);

    Eigen::Matrix4d transform;

    transform << ct, -st * ca, st * sa, link.a * ct,
        st, ct * ca, -ct * sa, link.a * st,
        0, sa, ca, link.d,
        0, 0, 0, 1;

    return transform;
}

Eigen::Matrix4d SpatialRobot::getEndEffectorTransform() const
{
    Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();

    for (int i = 0; i < 6; i++)
    {
        transform *= getDHTransform(i);
    }

    return transform;
}

std::array<Eigen::Vector3d, 7> SpatialRobot::getJointPositions() const
{
    std::array<Eigen::Vector3d, 7> positions;

    Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();

    positions[0] = Eigen::Vector3d(0.0, 0.0, 0.0);

    for (int i = 0; i < 6; i++)
    {
        transform *= getDHTransform(i);

        positions[i + 1] = transform.block<3, 1>(0, 3);
    }

    return positions;
}
