
#include "Robot.h"

#include <cmath>

Robot::Robot(double l1, double l2, double l3)
{
    linkLengths = { l1, l2, l3 };

    // Initially, all joints are at zero degrees
    jointAngles = { 0.0, 0.0, 0.0 };
}

void Robot::setJointAngles(double q1, double q2, double q3)
{
    jointAngles = { q1, q2, q3 };
}

Eigen::Vector3d Robot::getEndEffectorPosition() const
{
    // Start at the robot's base
    Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();

    // Process each joint and link
    for (int i = 0; i < 3; i++)
    {
        double angle = jointAngles[i];
        double length = linkLengths[i];

        double c = std::cos(angle);
        double s = std::sin(angle);

        // Rotation around Z followed by translation along local X
        Eigen::Matrix4d linkTransform;

        linkTransform <<
            c, -s, 0, length * c,
            s,  c, 0, length * s,
            0,  0, 1, 0,
            0,  0, 0, 1;

        transform = transform * linkTransform;
    }

    // Extract the final X, Y and Z coordinates
    return transform.block<3, 1>(0, 3);
}
