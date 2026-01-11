#include "raylib.h"

#define RAYGUI_IMPLEMENTATION
#include "raygui.h"
#include "raymath.h"

#include "kinematics.h"
#include <vector>
#include <string>
#include <cstdio>
#include <cstring>
#include <cstdlib>

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <errno.h>

static int serialFd = -1;
static char serialBuffer[256] = {0};
static int serialBufferPos = 0;

// Scale factor for movement amplification
static float movementScale = 10.0f;

// Scale factors for rotation amplification
static float pitchScale = 3.5f;
static float rollScale = 3.5f;

static Vector3 worldOffset = { 0, 0, 0 };

// Haptic Wand Kinematic Parameters (from past projects)
// offsets applied to convert encoder/pot values to kinematic model angles
static const double KIN_OFFSETS[6] = { 
    0.12760527954869, 
    3.0139873740411, 
    0.12760527954869, 
    3.0139873740411, 
    0.0, 
    0.0 
};

// Sign flips
static const float KIN_SIGNS[6] = { -1.0f, -1.0f, 1.0f, 1.0f, -1.0f, -1.0f };

// Raw encoder values
static float rawEncoderValues[6] = { 0 };

// Filtering and Unwrapping State
static float filteredAngles[6] = { 0 };
static float prevRawAngles[6] = { 0 };
static bool firstReading = true;

float NormalizeAngle(float angle) {
    while (angle <= -180.0f) angle += 360.0f;
    while (angle > 180.0f) angle -= 360.0f;
    return angle;
}

float UnwrapAngle(float angle, float prev) {
    float diff = angle - prev;
    if (diff > 180.0f) diff -= 360.0f;
    else if (diff < -180.0f) diff += 360.0f;
    return prev + diff;
}

float LowPassFilter(float current, float prev, float alpha) {
    return prev + alpha * (current - prev);
}

// Calibration offsets
static float calibrationOffsets[6] = { 0 };
static bool isCalibrated = false;

void PerformCalibration() {
    for (int j = 0; j < 6; j++) {
        calibrationOffsets[j] = rawEncoderValues[j];
        prevRawAngles[j] = 0; 
        filteredAngles[j] = 0; 
        firstReading = true; 
    }
    
    double thetaRad[6];
    for (int j=0; j<6; j++) {
            float raw = 0; 
            float modelTheta = (raw * DEG2RAD * KIN_SIGNS[j]) + (float)KIN_OFFSETS[j];
            thetaRad[j] = modelTheta;
    }
    double homeWorld[5] = {0};
    ForwardKinematics(thetaRad, homeWorld);
    
    worldOffset.x = (float)homeWorld[0];
    worldOffset.y = (float)homeWorld[2]; // Z-up
    worldOffset.z = (float)homeWorld[1]; // Y-forward
    
    isCalibrated = true;
    TraceLog(LOG_INFO, "Calibrated! World Center Offset: %.4f, %.4f, %.4f", 
                worldOffset.x, worldOffset.y, worldOffset.z);
}

// Initialize serial port 
int initSerialPort(const char* portName) {
    int fd = open(portName, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) {
        TraceLog(LOG_ERROR, "Failed to open serial port %s: %s", portName, strerror(errno));
        return -1;
    }

    struct termios tty;
    memset(&tty, 0, sizeof(tty));
    
    if (tcgetattr(fd, &tty) != 0) {
        TraceLog(LOG_ERROR, "Failed to get serial port attributes: %s", strerror(errno));
        close(fd);
        return -1;
    }

    cfsetospeed(&tty, B115200);
    cfsetispeed(&tty, B115200);

    // 8N1 mode
    tty.c_cflag &= ~PARENB;
    tty.c_cflag &= ~CSTOPB;
    tty.c_cflag &= ~CSIZE;
    tty.c_cflag |= CS8;
    tty.c_cflag &= ~CRTSCTS;
    tty.c_cflag |= CREAD | CLOCAL;

    // Raw input mode
    tty.c_lflag &= ~ICANON;
    tty.c_lflag &= ~ECHO;
    tty.c_lflag &= ~ECHOE;
    tty.c_lflag &= ~ECHONL;
    tty.c_lflag &= ~ISIG;

    // Disable software flow control
    tty.c_iflag &= ~(IXON | IXOFF | IXANY);
    tty.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL);

    // Raw output
    tty.c_oflag &= ~OPOST;
    tty.c_oflag &= ~ONLCR;

    // Non-blocking read
    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 0;

    if (tcsetattr(fd, TCSANOW, &tty) != 0) {
        TraceLog(LOG_ERROR, "Failed to set serial port attributes: %s", strerror(errno));
        close(fd);
        return -1;
    }

    TraceLog(LOG_INFO, "Serial port %s opened successfully", portName);
    return fd;
}

bool readSerialAngles(int fd, float* angles) {
    if (fd < 0) return false;

    char buf[64];
    int bytesRead = read(fd, buf, sizeof(buf) - 1);
    
    if (bytesRead > 0) {
        for (int i = 0; i < bytesRead; i++) {
            char c = buf[i];
            if (c == '\n' || c == '\r') {
                if (serialBufferPos > 0) {
                    serialBuffer[serialBufferPos] = '\0';
                    
                    // Parse comma-separated values
                    float parsed[6] = {0};
                    int count = sscanf(serialBuffer, "%f,%f,%f,%f,%f,%f",
                                       &parsed[0], &parsed[1], &parsed[2],
                                       &parsed[3], &parsed[4], &parsed[5]);
                    
                    if (count == 6) {
                        // Store raw values
                        for (int j = 0; j < 6; j++) {
                            rawEncoderValues[j] = parsed[j];
                        }
                        
                        // Apply Kinematic Preprocessing
                        for (int j = 0; j < 6; j++) {
                            float thetaRad = parsed[j] * DEG2RAD;
                            
                            // Apply Calibration Offsets
                            thetaRad -= (calibrationOffsets[j] * DEG2RAD);
                            
                            float modelTheta = (thetaRad * KIN_SIGNS[j]) + (float)KIN_OFFSETS[j];

                            int mapIdx = j; 
                            
                            // Initialize filters
                            if (firstReading) {
                                prevRawAngles[mapIdx] = modelTheta;
                                filteredAngles[mapIdx] = modelTheta;
                            }
                            
                            // Filter
                            float filtered = LowPassFilter(modelTheta, filteredAngles[mapIdx], 0.3f);
                            filteredAngles[mapIdx] = filtered;
                            prevRawAngles[mapIdx] = modelTheta;

                            angles[mapIdx] = filtered;
                        }
                        firstReading = false;
                        serialBufferPos = 0;
                        return true;
                    }
                    serialBufferPos = 0;
                }
            } else if (serialBufferPos < (int)sizeof(serialBuffer) - 1) {
                serialBuffer[serialBufferPos++] = c;
            }
        }
    }
    return false;
}

void printUsage(const char* programName) {
    printf("Usage: %s [options]\n", programName);
    printf("Options:\n");
    printf("  --port <device>   Serial port for ESP32 (e.g., /dev/ttyUSB0)\n");
    printf("  --test            Enable test mode with manual sliders\n");
    printf("  --help            Show this help message\n");
}

int main(int argc, char* argv[])
{
    const char* serialPort = nullptr;
    bool testMode = false;
    
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--port") == 0 && i + 1 < argc) {
            serialPort = argv[++i];
        } else if (strcmp(argv[i], "--test") == 0) {
            testMode = true;
        } else if (strcmp(argv[i], "--help") == 0) {
            printUsage(argv[0]);
            return 0;
        } else {
            printf("Unknown option: %s\n", argv[i]);
            printUsage(argv[0]);
            return 1;
        }
    }
    
    if (!serialPort && !testMode) {
        printf("Error: Either --port or --test must be specified.\n\n");
        printUsage(argv[0]);
        return 1;
    }
    const int screenWidth = 1280;
    const int screenHeight = 720;

    SetConfigFlags(FLAG_MSAA_4X_HINT | FLAG_WINDOW_RESIZABLE);
    InitWindow(screenWidth, screenHeight, "Quanser Haptic Wand 3D Visualization");

    Camera3D camera = { 0 };
    camera.position = (Vector3){ 0.0f, 0.3f, 2.0f }; 
    camera.target = (Vector3){ 0.0f, 0.0f, 0.0f };
    camera.up = (Vector3){ 0.0f, 1.0f, 0.0f }; 
    camera.fovy = 45.0f;
    camera.projection = CAMERA_PERSPECTIVE;

    float jointAnglesDeg[6] = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f };
    
    
    const float minAngles[6] = { -40.0f, -80.0f, -40.0f, -80.0f, -180.0f, -180.0f };
    const float maxAngles[6] = {  40.0f,  80.0f,  40.0f,  80.0f,  180.0f,  180.0f };

    float cameraDistance = 2.0f; 
    
    float cameraAngleX = 0.0f; 
    float cameraAngleY = 0.15f;

    // Load wand model 
    Model wandModel = LoadModel("object_0.glb");
    bool wandLoaded = (wandModel.meshCount > 0);
    if (wandLoaded) {
        TraceLog(LOG_INFO, "Wand model loaded: %d meshes", wandModel.meshCount);
    } else {
        TraceLog(LOG_WARNING, "Failed to load wand model");
    }
    
    // Scale factor for the wand model

    float wandScale = 0.3f;

    SetTargetFPS(60);

    if (serialPort) {
        serialFd = initSerialPort(serialPort);
        if (serialFd < 0) {
            TraceLog(LOG_WARNING, "Continuing without serial connection");
        }
    }

    // Trail for wand tip position
    std::vector<Vector3> trailPoints;
    const int maxTrailPoints = 10000; // Limit to prevent memory issues
    
    Color backgroundColor = { 200, 220, 235, 255 }; 
    
    // Top-down camera
    Camera3D topCamera = { 0 };
    topCamera.position = (Vector3){ 0.0f, 5.0f, 0.0f }; 
    topCamera.target = (Vector3){ 0.0f, 0.0f, 0.0f };
    topCamera.up = (Vector3){ 0.0f, 0.0f, -1.0f }; 
    topCamera.fovy = 2.5f; 
    topCamera.projection = CAMERA_ORTHOGRAPHIC; 
    
    RenderTexture2D minimapTarget = LoadRenderTexture(250, 250);
    
    while (!WindowShouldClose())
    {

         if (IsKeyPressed(KEY_F)) {
             if (IsWindowMaximized()) RestoreWindow();
             else MaximizeWindow();
        }
        
        if (IsKeyPressed(KEY_C)) {
            PerformCalibration();
        }
            

        int scrW = GetScreenWidth();
        int scrH = GetScreenHeight();
        Vector2 mousePos = GetMousePosition();
        
        // Define UI Areas to ignore clicks
        bool overLeftUI = (mousePos.x < 320 && mousePos.y < 400);
        bool overTopRightUI = (mousePos.x > scrW - 270 && mousePos.y < 270);
        bool overBottomRightUI = (mousePos.x > scrW - 210 && mousePos.y > scrH - 100);
        bool overBottomLeftUI = (mousePos.x < 220 && mousePos.y > scrH - 50);
        bool overUI = overLeftUI || overTopRightUI || overBottomRightUI || overBottomLeftUI;

        if (IsMouseButtonDown(MOUSE_BUTTON_LEFT) && !overUI) {
             Vector2 delta = GetMouseDelta();
             cameraAngleX -= delta.x * 0.005f; // Sensitivity
             cameraAngleY += delta.y * 0.005f;
             
             // Clamp elevation to avoid flipping
             if (cameraAngleY > 1.5f) cameraAngleY = 1.5f;   // ~85 deg
             if (cameraAngleY < -1.5f) cameraAngleY = -1.5f; // ~-85 deg
        }

        if (IsKeyDown(KEY_DOWN))  cameraDistance += 0.05f;
        if (IsKeyDown(KEY_UP))    cameraDistance -= 0.05f;

        bool newData = false;
        if (serialFd >= 0) {
            newData = readSerialAngles(serialFd, jointAnglesDeg);
        } else if (testMode) {
            newData = true; 
        }
        
        // Auto-Calibration on first valid data
        if (newData && !isCalibrated) {
            PerformCalibration();
        }

        float wheel = GetMouseWheelMove();
        if (wheel != 0) {
            if (IsKeyDown(KEY_LEFT_CONTROL) || IsKeyDown(KEY_RIGHT_CONTROL)) {
                 cameraDistance -= wheel * 0.5f; 
            } else if (testMode) {
                if (mousePos.x >= 50 && mousePos.x <= 250) {
                    for (int i = 0; i < 6; i++) {
                        float yPos = 40 + i * 30.0f;
                        if (mousePos.y >= yPos && mousePos.y <= yPos + 20) {
                            jointAnglesDeg[i] += wheel * 1.0f; 
                            if (jointAnglesDeg[i] > maxAngles[i]) jointAnglesDeg[i] = maxAngles[i];
                            if (jointAnglesDeg[i] < minAngles[i]) jointAnglesDeg[i] = minAngles[i];
                        }
                    }
                }
            }
        }
        
        if (IsKeyDown(KEY_EQUAL) || IsKeyDown(KEY_KP_ADD)) cameraDistance -= 0.05f; // + key
        if (IsKeyDown(KEY_MINUS) || IsKeyDown(KEY_KP_SUBTRACT)) cameraDistance += 0.05f; // - key

        if (cameraDistance < 0.5f) cameraDistance = 0.5f;
        if (cameraDistance > 10.0f) cameraDistance = 10.0f;

        if (IsKeyPressed(KEY_R)) {
             cameraDistance = 2.0f;
             cameraAngleX = 0.0f;
             cameraAngleY = 0.15f;
        }

        camera.position.x = cameraDistance * sinf(cameraAngleX) * cosf(cameraAngleY);
        camera.position.z = cameraDistance * cosf(cameraAngleX) * cosf(cameraAngleY);
        camera.position.y = cameraDistance * sinf(cameraAngleY);

        double thetaRad[6];
        for (int i = 0; i < 6; i++) {
            if (serialPort) {
                thetaRad[i] = jointAnglesDeg[i]; 
            } else {
                thetaRad[i] = jointAnglesDeg[i] * DEG2RAD; 
            }
        }

        double world[5] = { 0 }; 
        ForwardKinematics(thetaRad, world);
        
        float worldX = (float)world[0];
        float worldY = (float)world[2]; // Z becomes Y
        float worldZ = (float)world[1]; // Y becomes Z
        
        Vector3 basePos = { 
            (worldX - worldOffset.x) * movementScale,      
            -(worldY - worldOffset.y) * movementScale,     
            -(worldZ - worldOffset.z) * movementScale      
        };
        
        Quaternion q = QuaternionFromEuler((float)(world[3] * pitchScale), 0.0f, (float)(-world[4] * rollScale));
        float wandTipOffset = 0.5f * wandScale; 
        Vector3 tipOffset = Vector3RotateByQuaternion((Vector3){0, -wandTipOffset, 0}, q);
        Vector3 actualTipPos = Vector3Add(basePos, tipOffset);

        BeginDrawing();
            ClearBackground(backgroundColor);
            
            BeginTextureMode(minimapTarget);
            ClearBackground(RAYWHITE);
            BeginMode3D(topCamera);
            DrawGrid(10, 1.0f);
            
            for (size_t i = 1; i < trailPoints.size(); i++) {
                DrawLine3D(trailPoints[i-1], trailPoints[i], DARKBLUE); // High contrast for map
            }
            
            DrawSphere(actualTipPos, 0.08f, RED);
            
            DrawLine3D((Vector3){-0.5f,0,0}, (Vector3){0.5f,0,0}, GRAY);
            DrawLine3D((Vector3){0,0,-0.5f}, (Vector3){0,0,0.5f}, GRAY);
            EndMode3D();
            DrawText("Trail Map (Top-Down)", 5, 5, 10, DARKGRAY);
            DrawText("Front", 250/2 - 15, 5, 10, GRAY);
            DrawRectangleLines(0, 0, 250, 250, DARKGRAY);
            EndTextureMode();
        
            BeginMode3D(camera);
            Color trailColor = { 128, 0, 128, 255 }; // Purple
            for (size_t i = 1; i < trailPoints.size(); i++) {
                DrawLine3D(trailPoints[i-1], trailPoints[i], trailColor);
            }
            
            DrawLine3D((Vector3){0,0,0}, (Vector3){0.5f,0,0}, RED);
            DrawLine3D((Vector3){0,0,0}, (Vector3){0,0.5f,0}, GREEN);
            DrawLine3D((Vector3){0,0,0}, (Vector3){0,0,0.5f}, BLUE);
            
            DrawSphere((Vector3){0.5f, 0, 0}, 0.02f, RED);
            DrawSphere((Vector3){0, 0.5f, 0}, 0.02f, GREEN);
            DrawSphere((Vector3){0, 0, 0.5f}, 0.02f, BLUE);
        
                
            if (trailPoints.empty() || Vector3Distance(trailPoints.back(), actualTipPos) > 0.001f) {
                if ((int)trailPoints.size() < maxTrailPoints) {
                    trailPoints.push_back(actualTipPos);
                }
            }
            
            if (wandLoaded) {
                Matrix scaleMatrix = MatrixScale(wandScale, wandScale, wandScale);
                
                Matrix modelFixRot = MatrixRotateY(PI); 
                
                Matrix rotMatrix = QuaternionToMatrix(q);
                Matrix transMatrix = MatrixTranslate(basePos.x, basePos.y, basePos.z);
                wandModel.transform = MatrixMultiply(MatrixMultiply(MatrixMultiply(scaleMatrix, modelFixRot), rotMatrix), transMatrix);
                DrawModel(wandModel, (Vector3){0, 0, 0}, 1.0f, WHITE);
                } else {
                    DrawSphere(basePos, 0.05f, RED);
                }
                
                Vector3 axisX = Vector3RotateByQuaternion((Vector3){0.1f, 0, 0}, q);
                Vector3 axisY = Vector3RotateByQuaternion((Vector3){0, 0.1f, 0}, q);
                Vector3 axisZ = Vector3RotateByQuaternion((Vector3){0, 0, 0.1f}, q);

                DrawLine3D(basePos, Vector3Add(basePos, axisX), RED);
                DrawLine3D(basePos, Vector3Add(basePos, axisY), GREEN);
                DrawLine3D(basePos, Vector3Add(basePos, axisZ), BLUE);

            EndMode3D();

            DrawText("Joint Angles (Degrees)", 10, 10, 20, DARKGRAY);
            
            const char* jointLabels[6] = { "Enc0 (θ0)", "Enc1 (θ1)", "Enc2 (θ2)", "Enc3 (θ3)", "Enc4 (Gimbal)", "Enc5 (Gimbal)" };
            
            if (testMode) {
                for (int i = 0; i < 6; i++) {
                    char label[32];
                    sprintf(label, "%s", jointLabels[i]);
                    
                    char val[32];
                    sprintf(val, "%.1f", jointAnglesDeg[i]);
                    GuiSlider((Rectangle){ 100, 40 + i * 30.0f, 200, 20 }, label, val, &jointAnglesDeg[i], minAngles[i], maxAngles[i]);
                }
            } else {
                for (int i = 0; i < 6; i++) {
                    char buf[64];
                    float valDeg = jointAnglesDeg[i];
                    if (serialFd >= 0) {
                        valDeg *= RAD2DEG;
                    }
                    sprintf(buf, "%s: %.2f", jointLabels[i], valDeg);
                    DrawText(buf, 10, 40 + i * 25, 18, DARKGRAY);
                }
                if (serialFd >= 0) {
                    DrawText("ESP32 Connected", 10, 200, 18, DARKGREEN);
                } else {
                    DrawText("ESP32 Disconnected", 10, 200, 18, MAROON);
                }
                
            }
            
            // Display World Coords
            DrawText("End-Effector (X, Y, Z, A, B)", 10, 240, 20, DARKGRAY);
            char coords[256];
            sprintf(coords, "X: %.3f\nY: %.3f\nZ: %.3f\nA: %.1f\nB: %.1f", 
                    world[0], world[2], world[1], 
                    world[3] * RAD2DEG, world[4] * RAD2DEG);
            DrawText(coords, 10, 270, 20, BLACK);
            
            DrawText("Controls: Left Click Drag to Rotate, UP/DOWN to Zoom, R to Reset", 350, 10, 18, DARKGRAY);

            // Screen dimensions for UI layout
            int screenW = GetScreenWidth();
            int screenH = GetScreenHeight();
            
            if (GuiButton((Rectangle){ 10, (float)(screenH - 35), 100, 25 }, "Clear Trail")) {
                trailPoints.clear();
            }
            char trailInfo[32];
            sprintf(trailInfo, "Trail: %d pts", (int)trailPoints.size());
            DrawText(trailInfo, 120, screenH - 30, 16, DARKGRAY);
            
            DrawText(trailInfo, 120, screenH - 30, 16, DARKGRAY);
            
            int mapW = 250;
            int mapH = 250;
            int mapX = screenW - mapW - 10;
            int mapY = 10;
            
            DrawTextureRec(minimapTarget.texture, (Rectangle){ 0, 0, (float)minimapTarget.texture.width, (float)-minimapTarget.texture.height }, (Vector2){ (float)mapX, (float)mapY }, WHITE);
            
            DrawRectangleLines(mapX, mapY, mapW, mapH, DARKGRAY);


            
            char scaleBuf[32];
            sprintf(scaleBuf, "Pos Scale: %.1f", movementScale);
            GuiSlider((Rectangle){ (float)screenW/2 - 100, (float)screenH - 85, 200, 20 }, "1x", scaleBuf, &movementScale, 1.0f, 20.0f);
            
            char pitchScaleBuf[32];
            sprintf(pitchScaleBuf, "Pitch Scale: %.1f", pitchScale);
            GuiSlider((Rectangle){ (float)screenW/2 - 100, (float)screenH - 60, 200, 20 }, "1x", pitchScaleBuf, &pitchScale, 0.0f, 7.0f);

            char rollScaleBuf[32];
            sprintf(rollScaleBuf, "Roll Scale: %.1f", rollScale);
            GuiSlider((Rectangle){ (float)screenW/2 - 100, (float)screenH - 35, 200, 20 }, "1x", rollScaleBuf, &rollScale, 0.0f, 7.0f);

            if (GuiButton((Rectangle){ (float)screenW - 120, (float)screenH - 35, 110, 25 }, "Reset Camera (R)")) {
                 cameraDistance = 2.0f;
                 cameraAngleX = 0.0f;
                 cameraAngleY = 0.15f;
            }


        EndDrawing();
    }

    // Cleanup
    if (serialFd >= 0) {
        close(serialFd);
        serialFd = -1;
    }
    
    if (wandLoaded) {
        UnloadModel(wandModel);
    }
    
    UnloadRenderTexture(minimapTarget);

    CloseWindow();

    return 0;
}
