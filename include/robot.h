
#ifndef ROBOT_H
#define ROBOT_H

#include <array>
#include <Eigen/Core>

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

    // Set all three joint angles
    void setJointAngles(double q1, double q2, double q3);

    std::array<Eigen::Vector3d, 4> getJointPositions() const;

    // Calculate the end-effector position
    Eigen::Vector3d getEndEffectorPosition() const;
};

#endif
