
#ifndef ROBOT_H
#define ROBOT_H

#include <array>
#include <Eigen/Core>

struct IKResult
{
    bool reachable;
    double q1;
    double q2;
};

struct DHLink
{
    double a;           // Link length
    double alpha;       // Link twist (radians)
    double d;           // Link offset
    double thetaOffset; // Fixed joint angle offset (radians)
};

class Robot
{
private:
    // Length of each link
    std::array<double, 3> linkLengths;

    // Angle of each revolute joint, in radians
    std::array<double, 3> jointAngles;

public:
    // Constructor
    Robot(double l1, double l2, double l3);
    IKResult solveIK(double x, double y) const;

    // Set all three joint angles
    void setJointAngles(double q1, double q2, double q3);

    std::array<Eigen::Vector3d, 4> getJointPositions() const;

    // Calculate the end-effector position
    Eigen::Vector3d getEndEffectorPosition() const;
};

class SpatialRobot
{
private:
    // Six DH parameter sets
    std::array<DHLink, 6> links;

    // Six independent joint angles (radians)
    std::array<double, 6> jointAngles;

public:
    // Constructor
    SpatialRobot();

    // Set all six joint angles
    void setJointAngles(
        const std::array<double, 6>& angles
    );

    // Get current joint angles
    const std::array<double, 6>& getJointAngles() const;

    // Calculate transformation between two successive frames
    Eigen::Matrix4d getDHTransform(
        int jointIndex
    ) const;

    // Calculate complete forward kinematics
    Eigen::Matrix4d getEndEffectorTransform() const;
    std::array<Eigen::Vector3d, 7> getJointPositions() const;
};

#endif
