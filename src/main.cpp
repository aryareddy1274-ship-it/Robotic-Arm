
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

double DrawValueSlider(Font font, const char *label,
                       double value, double minValue,
                       double maxValue, int x, int y)
{
    Rectangle track = {
        (float)x, (float)y, 220.0f, 8.0f};

    Vector2 mouse = GetMousePosition();

    if (IsMouseButtonDown(MOUSE_BUTTON_LEFT) &&
        CheckCollisionPointRec(mouse,
                               {track.x - 8, track.y - 12,
                                track.width + 16, track.height + 24}))
    {
        double ratio = (mouse.x - track.x) / track.width;
        ratio = std::clamp(ratio, 0.0, 1.0);

        value = minValue + ratio * (maxValue - minValue);
    }

    float ratio = (float)((value - minValue) /
                          (maxValue - minValue));

    float knobX = track.x + ratio * track.width;

    DrawTextEx(font,
               TextFormat("%s: %.2f", label, value),
               {(float)x, (float)y - 28}, 18, 1, RAYWHITE);

    DrawRectangleRec(track, GRAY);
    DrawRectangleRec(
        {track.x, track.y, knobX - track.x, track.height},
        SKYBLUE);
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
    SpatialRobot spatialRobot;
    bool cameraMode = false;

    double q4 = 0.0;
    double q5 = 0.0;
    double q6 = 0.0;
    IKResult result = robot.solveIK(2.0, 2.0);

    if (result.reachable)
    {
        std::cout << "IK Solution\n";
        std::cout << "Q1: " << result.q1 * RAD2DEG << std::endl;
        std::cout << "Q2: " << result.q2 * RAD2DEG << std::endl;
    }
    else
    {
        std::cout << "Target unreachable\n";
    }
    // Joint angles in radians
    double q1 = 0.0;
    double q2 = 0.0;
    double q3 = 0.0;

    double targetX = 2.0;
    double targetY = 2.0;

    bool ikReachable = false;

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

    camera.position = {4.0f, 4.0f, 4.0f};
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
        if (cameraMode)
        {
            UpdateCamera(&camera, CAMERA_FREE);
        }
        // Free camera controls
        // Mouse wheel zoom
        float zoom = GetMouseWheelMove();

        if (zoom != 0.0f)
        {
            float dx = camera.position.x - camera.target.x;
            float dy = camera.position.y - camera.target.y;
            float dz = camera.position.z - camera.target.z;

            float distance = sqrtf(dx * dx + dy * dy + dz * dz);

            distance -= zoom * 0.8f;
            distance = std::clamp(distance, 1.5f, 20.0f);

            float scale = distance / sqrtf(dx * dx + dy * dy + dz * dz);

            camera.position.x = camera.target.x + dx * scale;
            camera.position.y = camera.target.y + dy * scale;
            camera.position.z = camera.target.z + dz * scale;
        }
        // Joint control speed (radians per second)
        double speed = 1.0 * GetFrameTime();

        if (!cameraMode)
        {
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

            if (IsKeyDown(KEY_R))
                q4 += speed;
            if (IsKeyDown(KEY_F))
                q4 -= speed;

            if (IsKeyDown(KEY_T))
                q5 += speed;
            if (IsKeyDown(KEY_G))
                q5 -= speed;

            if (IsKeyDown(KEY_Y))
                q6 += speed;
            if (IsKeyDown(KEY_H))
                q6 -= speed;
        }

        // Apply joint limits: -180 to +180 degrees
        q1 = std::clamp(q1, minLimits[0], maxLimits[0]);
        q2 = std::clamp(q2, minLimits[1], maxLimits[1]);
        q3 = std::clamp(q3, minLimits[2], maxLimits[2]);
        q4 = std::clamp(q4, -static_cast<double>(PI), static_cast<double>(PI));
        q5 = std::clamp(q5, -static_cast<double>(PI), static_cast<double>(PI));
        q6 = std::clamp(q6, -static_cast<double>(PI), static_cast<double>(PI));

        // Update spatial robot joint angles
        std::array<double, 6> angles = {
            q1, q2, q3, q4, q5, q6};

        spatialRobot.setJointAngles(angles);

        auto positions = spatialRobot.getJointPositions();

        Vector3 jointPositions[7];

        for (int i = 0; i < 7; i++)
        {
            jointPositions[i] = {
                (float)positions[i].x(),
                (float)positions[i].y(),
                (float)positions[i].z()};
        }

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
        // Draw all six spatial links and seven joints
        for (int i = 0; i < 6; i++)
        {
            DrawCylinderEx(
                jointPositions[i],
                jointPositions[i + 1],
                0.16f,
                0.16f,
                16,
                BLUE);
        }

        // Draw joints
        for (int i = 0; i < 7; i++)
        {
            DrawSphere(jointPositions[i], 0.15f, RED);
        }

        // Highlight end effector
        DrawSphere(jointPositions[6], 0.20f, GREEN);
        EndMode3D();
        // Camera mode toggle
        Rectangle cameraButton = {380, 20, 180, 40};

        DrawRectangleRec(
            cameraButton,
            cameraMode ? DARKGREEN : DARKBLUE);

        DrawText(
            cameraMode ? "CAMERA: ON" : "CAMERA: OFF",
            395, 31, 18, WHITE);

        if (CheckCollisionPointRec(GetMousePosition(), cameraButton) &&
            IsMouseButtonPressed(MOUSE_BUTTON_LEFT))
        {
            cameraMode = !cameraMode;
        }
        // Robot information panel

        DrawRectangle(10, 10, 350, 480, Fade(BLACK, 0.88f));

        DrawTextEx(uiFont, "ROBOT JOINT CONTROLS",
                   {20, 20}, 22, 1, RAYWHITE);

        q1 = DrawJointSlider(uiFont, "Joint 1",
                             q1, minLimits[0], maxLimits[0], 25, 85);

        q2 = DrawJointSlider(uiFont, "Joint 2",
                             q2, minLimits[1], maxLimits[1], 25, 145);

        q3 = DrawJointSlider(uiFont, "Joint 3",
                             q3, minLimits[2], maxLimits[2], 25, 205);

        // Inverse kinematics controls
        DrawTextEx(uiFont, "INVERSE KINEMATICS",
                   {20, 245}, 20, 1, GOLD);

        targetX = DrawValueSlider(uiFont, "Target X",
                                  targetX, -5.5, 5.5, 25, 300);

        targetY = DrawValueSlider(uiFont, "Target Y",
                                  targetY, -5.5, 5.5, 25, 360);

        // Solve button
        Rectangle solveButton = {25, 395, 220, 38};

        DrawRectangleRec(solveButton, DARKBLUE);

        DrawTextEx(uiFont, "SOLVE IK",
                   {90, 402}, 20, 1, RAYWHITE);

        if (CheckCollisionPointRec(GetMousePosition(), solveButton) &&
            IsMouseButtonPressed(MOUSE_BUTTON_LEFT))
        {
            IKResult result = robot.solveIK(targetX, targetY);

            ikReachable = result.reachable;

            if (result.reachable)
            {
                q1 = result.q1;
                q2 = result.q2;
                q3 = 0.0;
            }
        }

        if (ikReachable)
        {
            DrawTextEx(uiFont, "Target reachable",
                       {25, 445}, 16, 1, GREEN);
        }
        else
        {
            DrawTextEx(uiFont, "Target not solved",
                       {25, 445}, 16, 1, RED);
        }
        EndDrawing();
    }
    UnloadFont(uiFont);
    // Close the application
    CloseWindow();

    return 0;
}
