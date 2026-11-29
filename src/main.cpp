
#include "raylib.h"
#include <iostream>
#include "Robot.h"
#include <iostream>

int main()
{
    // Create a robot with three links
Robot robot(2.0, 2.0, 1.5);

// Set joint angles: 30, 45 and -30 degrees
robot.setJointAngles(
    0.523599,
    0.785398,
    -0.523599
);

// Calculate end-effector position
Eigen::Vector3d position = robot.getEndEffectorPosition();

std::cout << "End Effector Position:\n";
std::cout << "X: " << position.x() << std::endl;
std::cout << "Y: " << position.y() << std::endl;
std::cout << "Z: " << position.z() << std::endl;
    // Create a window
    const int screenWidth = 1200;
    const int screenHeight = 800;

    InitWindow(screenWidth, screenHeight, "Robotic Arm Builder");

    // Set the frame rate
    SetTargetFPS(60);

    // Create a 3D camera
    Camera3D camera = { 0 };

    camera.position = { 8.0f, 8.0f, 8.0f };
    camera.target = { 0.0f, 0.0f, 0.0f };
    camera.up = { 0.0f, 1.0f, 0.0f };
    camera.fovy = 45.0f;
    camera.projection = CAMERA_PERSPECTIVE;

    // Main application loop
    while (!WindowShouldClose())
    {
        BeginDrawing();

        ClearBackground(RAYWHITE);

        // Draw the 3D scene
        BeginMode3D(camera);

        // Coordinate grid
        DrawGrid(20, 1.0f);

        // Coordinate axes
        DrawLine3D(
            { 0, 0, 0 },
            { 5, 0, 0 },
            RED
        );

        DrawLine3D(
            { 0, 0, 0 },
            { 0, 5, 0 },
            GREEN
        );

        DrawLine3D(
            { 0, 0, 0 },
            { 0, 0, 5 },
            BLUE
        );

        // Temporary 3D object
        DrawCube(
            { 0, 1, 0 },
            2.0f,
            2.0f,
            2.0f,
            ORANGE
        );

        DrawCubeWires(
            { 0, 1, 0 },
            2.0f,
            2.0f,
            2.0f,
            BLACK
        );

        EndMode3D();

        // 2D text overlay
        DrawText(
            "ROBOTIC ARM BUILDER",
            20,
            20,
            25,
            DARKGRAY
        );

        DrawText(
            "3D Viewport - Initial Test",
            20,
            55,
            18,
            GRAY
        );

        EndDrawing();
    }

    // Close the application
    CloseWindow();

    return 0;
}
