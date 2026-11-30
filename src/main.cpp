
#include "raylib.h"
#include <iostream>
#include "Robot.h"
#include <iostream>
#include <cmath>
#include <algorithm>
#include <array>

double DrawJointSlider(Font font, const char *label,
                       double value, double minValue,
                       double maxValue, int x, int y)
{
    Rectangle track = {
        (float)x, (float)y,
        220.0f, 8.0f};

    Vector2 mouse = GetMousePosition();

    // Update value while dragging the slider
    if (IsMouseButtonDown(MOUSE_BUTTON_LEFT) &&
        CheckCollisionPointRec(mouse,
                               {track.x - 8, track.y - 12,
                                track.width + 16, track.height + 24}))
    {
        double ratio = (mouse.x - track.x) / track.width;

        if (ratio < 0.0)
            ratio = 0.0;
        if (ratio > 1.0)
            ratio = 1.0;

        value = minValue + ratio * (maxValue - minValue);
    }

    // Calculate slider knob position
    float ratio = (float)((value - minValue) /
                          (maxValue - minValue));

    float knobX = track.x + ratio * track.width;

    // Draw label and current value
    DrawTextEx(font,
               TextFormat("%s: %.1f deg", label, value * RAD2DEG),
               {(float)x, (float)y - 28}, 18, 1, RAYWHITE);

    // Draw slider track
    DrawRectangleRec(track, GRAY);

    // Draw filled portion
    DrawRectangleRec(
        {track.x, track.y, knobX - track.x, track.height},
        SKYBLUE);

    // Draw knob
    DrawCircle((int)knobX, (int)(track.y + 4), 9, WHITE);

    return value;
}

int main()
{
    // Create a robot with three links
    const double L1 = 2.0;
    const double L2 = 2.0;
    const double L3 = 1.5;

    Robot robot(L1, L2, L3);
    // Joint angles in radians
    double q1 = 0.0;
    double q2 = 0.0;
    double q3 = 0.0;

    // Individual joint limits in radians
    std::array<double, 3> minLimits = {
        -PI,
        -PI / 2.0,
        -3.0 * PI / 4.0};

    std::array<double, 3> maxLimits = {
        PI,
        PI / 2.0,
        3.0 * PI / 4.0};

    // Create a window
    const int screenWidth = 1200;
    const int screenHeight = 800;

    SetConfigFlags(FLAG_WINDOW_RESIZABLE);
    InitWindow(screenWidth, screenHeight, "Robotic Arm Builder");
    Font uiFont = LoadFontEx("C:/Windows/Fonts/segoeui.ttf", 32, nullptr, 0);
    SetTextureFilter(uiFont.texture, TEXTURE_FILTER_BILINEAR);

    // Set the frame rate
    SetTargetFPS(60);

    // Create a 3D camera
    Camera3D camera = {0};

    camera.position = {8.0f, 8.0f, 8.0f};
    camera.target = {0.0f, 0.0f, 0.0f};
    camera.up = {0.0f, 1.0f, 0.0f};
    camera.fovy = 45.0f;
    camera.projection = CAMERA_PERSPECTIVE;

    // Main application loop
    while (!WindowShouldClose())
    {
        if (IsKeyPressed(KEY_F11))
        {
            ToggleFullscreen();
        }
        // Joint control speed (radians per second)
        double speed = 1.0 * GetFrameTime();

        if (IsKeyDown(KEY_Q))
            q1 += speed;
        if (IsKeyDown(KEY_A))
            q1 -= speed;

        if (IsKeyDown(KEY_W))
            q2 += speed;
        if (IsKeyDown(KEY_S))
            q2 -= speed;

        if (IsKeyDown(KEY_E))
            q3 += speed;
        if (IsKeyDown(KEY_D))
            q3 -= speed;

        // Apply joint limits: -180 to +180 degrees
        q1 = std::clamp(q1, minLimits[0], maxLimits[0]);
        q2 = std::clamp(q2, minLimits[1], maxLimits[1]);
        q3 = std::clamp(q3, minLimits[2], maxLimits[2]);

        // Update robot joint angles
        robot.setJointAngles(q1, q2, q3);
        // Calculate end-effector position
        Eigen::Vector3d position = robot.getEndEffectorPosition();
        auto positions = robot.getJointPositions();

        Vector3 base = {0.0f, 0.2f, 0.0f};

        Vector3 joint1 = {
            (float)positions[1].x(),
            0.2f,
            (float)positions[1].y()};

        Vector3 joint2 = {
            (float)positions[2].x(),
            0.2f,
            (float)positions[2].y()};

        Vector3 endEffector = {
            (float)positions[3].x(),
            0.2f,
            (float)positions[3].y()};
        BeginDrawing();

        ClearBackground(RAYWHITE);

        // Draw the 3D scene
        BeginMode3D(camera);

        // Coordinate grid
        DrawGrid(20, 1.0f);

        // Coordinate axes
        DrawLine3D(
            {0, 0, 0},
            {5, 0, 0},
            RED);

        DrawLine3D(
            {0, 0, 0},
            {0, 5, 0},
            GREEN);

        DrawLine3D(
            {0, 0, 0},
            {0, 0, 5},
            BLUE);

        // Draw robotic arm links
        DrawCylinderEx(base, joint1, 0.12f, 0.12f, 12, RED);
        DrawCylinderEx(joint1, joint2, 0.10f, 0.10f, 12, BLUE);
        DrawCylinderEx(joint2, endEffector, 0.08f, 0.08f, 12, ORANGE);

        // Draw joints
        DrawSphere(base, 0.18f, DARKGRAY);
        DrawSphere(joint1, 0.16f, RED);
        DrawSphere(joint2, 0.14f, BLUE);
        DrawSphere(endEffector, 0.12f, GREEN);
        EndMode3D();
        // Robot information panel

        DrawRectangle(10, 10, 310, 230, Fade(BLACK, 0.85f));

        DrawTextEx(uiFont, "ROBOT JOINT CONTROLS",
                   {20, 20}, 22, 1, RAYWHITE);

        q1 = DrawJointSlider(uiFont, "Joint 1",
                             q1, minLimits[0], maxLimits[0], 25, 85);

        q2 = DrawJointSlider(uiFont, "Joint 2",
                             q2, minLimits[1], maxLimits[1], 25, 145);

        q3 = DrawJointSlider(uiFont, "Joint 3",
                             q3, minLimits[2], maxLimits[2], 25, 205);

        EndDrawing();
    }
    UnloadFont(uiFont);
    // Close the application
    CloseWindow();

    return 0;
}
