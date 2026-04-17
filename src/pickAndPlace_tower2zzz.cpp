/*
 * pickAndPlace.cpp  –  2-cube tower pick & place
 *
 * Detection uses findObject2DPosition / findObject3DPosition exactly as
 * main.cpp does, so if the colour is visible there it will work here too.
 *
 * Flow
 * ────
 *  For each cube (i = 0, 1):
 *  1. HOME   – move robot to overview pose, open gripper
 *  2. SCAN   – live detection loop until cube seen for N_STABLE consecutive frames
 *  3. PICK   – approach above → descend → grip → lift
 *  4. PLACE  – move above tower layer i → descend → release → retract
 *
 *  Cube 0 is placed at TOWER_Z (floor level).
 *  Cube 1 is placed at TOWER_Z + CUBE_HEIGHT (on top of cube 0).
 */

#include <chrono>
#include <thread>
#include <iostream>
#include <cstdlib>
#include <ctime>

#include <opencv2/opencv.hpp>
#include "opencv2/highgui/highgui.hpp"
#include "opencv2/imgproc/imgproc.hpp"
#include <opencv2/calib3d.hpp>

#include "ReadWriteFunctions.h"
#include "ImageProcessing.h"
#include "Kinematics.h"
#include "DynamixelHandler.h"
#include "RobotControl.h"
#include "Utils.h"

// ── file paths ────────────────────────────────────────────────────────────────
#define STEREO_PARAMS_FILENAME   "./data/stereo_params.xml"
#define COLOR_PARAMS_FILENAME    "./data/color_params.xml"
#define CAM_ROBOT_CALIB_FILENAME "./data/camrobot_params.xml"

// ── camera ────────────────────────────────────────────────────────────────────
#define CAM_LEFT_INDEX           4
#define CAM_RIGHT_INDEX          2
#define RESOLUTION_MAX           800
#define STRUCTURAL_ELEMENTS_SIZE 5
#define AREA_THRESHOLD           1000
#define FPS                      30.0

// ── robot ─────────────────────────────────────────────────────────────────────
#define ROBOT_PORT_NAME  "/dev/ttyUSB0"
#define ROBOT_PROTOCOL   2.0
#define ROBOT_BAUDRATE   1000000
#define ROBOT_L1   3.0f
#define ROBOT_L2   7.0f
#define ROBOT_L3  11.0f

// Home / scan pose – arm raised so camera sees the whole workspace
#define HOME_Q1_DEG    0.0f
#define HOME_Q2_DEG  0.0f
#define HOME_Q3_DEG    0.0f
#define GRIPPER_OPEN   -60.0f
#define GRIPPER_CLOSE   20.0f
#define GRIPPER_REPEAT   5    // send the gripper command this many times
#define GRIPPER_REPEAT_MS 200 // ms between each repeat

// Tower deposit position in the robot frame [cm]
#define TOWER_X  15.0f
#define TOWER_Y   0.0f
#define TOWER_Z   7.5f        // height at which the first cube bottom rests
#define CUBE_HEIGHT 3.5f      // edge length of one cube [cm] – tune to your cube

// Vertical clearance when approaching / departing [cm]
#define CLEARANCE  5.0f

// How many consecutive frames with valid detections before we lock in [frames]
#define N_STABLE 5

// Settle times [ms]
#define MOVE_MS 1500
#define GRIP_MS  800

// ── helpers ───────────────────────────────────────────────────────────────────

static void wait(int ms) {
    std::this_thread::sleep_for(std::chrono::milliseconds(ms));
}

// Send open/close command repeatedly via the dedicated controlGripper path.
// This avoids the full moveJoint packet which was suppressing the gripper servo.
static void gripOpen(DynamixelHandler& dxl)
{
    std::cout << "  [GRIP] OPEN  (sending " << GRIPPER_REPEAT << " times)" << std::endl;
    for (int i = 0; i < GRIPPER_REPEAT; ++i)
    {
        openGripper(dxl);
        wait(GRIPPER_REPEAT_MS);
    }
}

static void gripClose(DynamixelHandler& dxl)
{
    std::cout << "  [GRIP] CLOSE (sending " << GRIPPER_REPEAT << " times)" << std::endl;
    for (int i = 0; i < GRIPPER_REPEAT; ++i)
    {
        closeGripper(dxl);
        wait(GRIPPER_REPEAT_MS);
    }
}

// Move joints (radians) + gripper, then wait ms.
static void go(DynamixelHandler& dxl,
               float q1, float q2, float q3, float grip,
               int ms = MOVE_MS)
{
    std::cout << "  [MOVE] q=(" << q1 << ", " << q2 << ", " << q3
              << ")  grip=" << grip << std::endl;
    moveJoint(dxl, q1, q2, q3, grip);
    wait(ms);
}

// Compute IK → move to Cartesian XYZ (robot frame, cm).
// Returns false if no IK solution exists.
static bool goXYZ(DynamixelHandler& dxl,
                  float x, float y, float z, float grip,
                  float L1, float L2, float L3,
                  int ms = MOVE_MS)
{
    std::vector<float> qi = computeInverseKinematics(x-2, y*2.8, z-6, L1, L2, L3);

    float q1, q2, q3;
    if      (qi[0] >= 2) { q1 = qi[4]; q2 = qi[5]; q3 = qi[6]; }
    else if (qi[0] >= 1) { q1 = qi[1]; q2 = qi[2]; q3 = qi[3]; }
    else {
        std::cerr << "  [IK] No solution for ("
                  << x << ", " << y << ", " << z << ")" << std::endl;
        return false;
    }
    go(dxl, q1, q2, q3, grip, ms);
    return true;
}

// ── scanCube: run detection loop until a stable 3-D position is found ────────
// Returns true and fills rx/ry/rz (robot frame, cm) on success.
// Resets the line-overlay images on entry so each scan starts clean.
static bool scanCube(cv::VideoCapture& camL, cv::VideoCapture& camR,
                     const cv::Mat& stereoMapL_x, const cv::Mat& stereoMapL_y,
                     const cv::Mat& stereoMapR_x, const cv::Mat& stereoMapR_y,
                     const cv::Mat& Q, const cv::Mat& robotCamTransform,
                     int iLowH, int iLowS, int iLowV,
                     int iHighH, int iHighS, int iHighV,
                     float& rx, float& ry, float& rz)
{
    cv::Mat imgTmp;
    camL.read(imgTmp);
    cv::Mat imgLinesL = cv::Mat::zeros(imgTmp.size(), CV_8UC3);
    cv::Mat imgLinesR = cv::Mat::zeros(imgTmp.size(), CV_8UC3);

    int iLastXL = -1, iLastYL = -1;
    int iLastXR = -1, iLastYR = -1;
    double sumX = 0, sumY = 0, sumZ = 0;
    int stableCount = 0;

    while (true)
    {
        cv::Mat frameL, frameR, niceL, niceR, thresL, thresR;

        if (!camL.read(frameL) || !camR.read(frameR)) {
            std::cerr << "[WARNING] Frame grab failed\n";
            return false;
        }

        cv::remap(frameL, niceL, stereoMapL_x, stereoMapL_y,
                  cv::INTER_LANCZOS4, cv::BORDER_CONSTANT, 0);
        cv::remap(frameR, niceR, stereoMapR_x, stereoMapR_y,
                  cv::INTER_LANCZOS4, cv::BORDER_CONSTANT, 0);

        findObject2DPosition(niceL, thresL,
                             iLowH, iLowS, iLowV,
                             iHighH, iHighS, iHighV,
                             STRUCTURAL_ELEMENTS_SIZE, AREA_THRESHOLD,
                             iLastXL, iLastYL, imgLinesL);
        findObject2DPosition(niceR, thresR,
                             iLowH, iLowS, iLowV,
                             iHighH, iHighS, iHighV,
                             STRUCTURAL_ELEMENTS_SIZE, AREA_THRESHOLD,
                             iLastXR, iLastYR, imgLinesR);

        cv::drawMarker(thresL, cv::Point(iLastXL, iLastYL),
                       cv::Scalar(0,255,255), cv::MARKER_CROSS, 10, 1);
        cv::drawMarker(thresR, cv::Point(iLastXR, iLastYR),
                       cv::Scalar(0,255,255), cv::MARKER_CROSS, 10, 1);

        double x3d, y3d, z3d;
        findObject3DPosition(iLastXR, iLastYR, iLastXL, iLastYL,
                             thresL, Q, x3d, y3d, z3d);

        std::cout << "[SCAN] L=(" << iLastXL << "," << iLastYL
                  << ")  R=(" << iLastXR << "," << iLastYR
                  << ")  XYZ_cam=(" << x3d << "," << y3d << "," << z3d
                  << ")  stable=" << stableCount << "/" << N_STABLE
                  << std::endl;

        cv::Mat thresCombined, niceCombined;
        cv::hconcat(thresL, thresR, thresCombined);
        cv::imshow("Thresholded", thresCombined);
        cv::Mat niceLA = niceL + imgLinesL;
        cv::Mat niceRA = niceR + imgLinesR;
        cv::hconcat(niceLA, niceRA, niceCombined);
        cv::imshow("Original", niceCombined);

        char key = (char)cv::waitKey(1000.0 / FPS);
        if (key == 27) {
            std::cout << "[INFO] Aborted by user.\n";
            return false;
        }

        if (iLastXL > 0 && iLastYL > 0 && iLastXR > 0 && iLastYR > 0)
        {
            sumX += x3d; sumY += y3d; sumZ += z3d;
            stableCount++;
            if (stableCount >= N_STABLE)
                break;
        }
        else
        {
            sumX = 0; sumY = 0; sumZ = 0;
            stableCount = 0;
        }
    }

    if (stableCount < N_STABLE)
        return false;

    double cubeX = sumX / N_STABLE;
    double cubeY = sumY / N_STABLE;
    double cubeZ = sumZ / N_STABLE;

    cv::Mat_<double> camPt(4, 1);
    camPt(0) = cubeX / 10.0;
    camPt(1) = cubeY / 10.0;
    camPt(2) = cubeZ / 10.0;
    camPt(3) = 1.0;
    cv::Mat_<double> robPt = robotCamTransform * camPt;

    rx = static_cast<float>(robPt(0));
    ry = static_cast<float>(robPt(1));
    rz = static_cast<float>(robPt(2));
    std::cout << "[SCAN] Cube in robot frame (cm): ("
              << rx << ", " << ry << ", " << rz << ")" << std::endl;
    return true;
}

// ── main ──────────────────────────────────────────────────────────────────────

int main(int argc, char** argv)
{
    srand(static_cast<unsigned>(time(nullptr)));

    DynamixelHandler dxl;
    float L1 = ROBOT_L1, L2 = ROBOT_L2, L3 = ROBOT_L3;

    int iLowH, iHighH, iLowS, iHighS, iLowV, iHighV;
    cv::Mat cameraMatrixL, distCoeffsL, cameraMatrixR, distCoeffsR;
    cv::Mat stereoMapL_x, stereoMapL_y, stereoMapR_x, stereoMapR_y, Q;
    cv::Mat robotCamTransform;

    // ════════════════════════════════════════════════════════════════════════
    std::cout << "======== INIT ========" << std::endl;

    std::string port = ROBOT_PORT_NAME;
    initRobot(dxl, port, ROBOT_PROTOCOL, ROBOT_BAUDRATE);

    if (!readColorParameters(COLOR_PARAMS_FILENAME,
                             iLowH, iHighH, iLowS, iHighS, iLowV, iHighV))
    { std::cerr << "[ERROR] Color params not loaded\n"; return 2; }

    if (!readStereoCameraParameters(STEREO_PARAMS_FILENAME,
                                    cameraMatrixL, distCoeffsL,
                                    cameraMatrixR, distCoeffsR,
                                    stereoMapL_x, stereoMapL_y,
                                    stereoMapR_x, stereoMapR_y, Q))
    { std::cerr << "[ERROR] Stereo params not loaded\n"; return 3; }

    if (!readCamRobotCalibrationParameters(CAM_ROBOT_CALIB_FILENAME,
                                           robotCamTransform))
    { std::cerr << "[ERROR] Cam/robot params not loaded\n"; return 3; }

    cv::VideoCapture camL(CAM_LEFT_INDEX,  cv::CAP_V4L2);
    cv::VideoCapture camR(CAM_RIGHT_INDEX, cv::CAP_V4L2);
    camL.set(cv::CAP_PROP_FRAME_HEIGHT, RESOLUTION_MAX);
    camL.set(cv::CAP_PROP_FRAME_WIDTH,  RESOLUTION_MAX);
    camR.set(cv::CAP_PROP_FRAME_HEIGHT, RESOLUTION_MAX);
    camR.set(cv::CAP_PROP_FRAME_WIDTH,  RESOLUTION_MAX);

    if (!camL.isOpened()) { std::cerr << "[ERROR] Left cam failed\n";  return 4; }
    if (!camR.isOpened()) { std::cerr << "[ERROR] Right cam failed\n"; return 5; }

    cv::namedWindow("Original",    cv::WINDOW_NORMAL);
    cv::resizeWindow("Original",    1280, 480);
    cv::namedWindow("Thresholded", cv::WINDOW_NORMAL);
    cv::resizeWindow("Thresholded", 1280, 480);

    // ════════════════════════════════════════════════════════════════════════
    // 2-cube tower loop
    // layer 0 → place at TOWER_Z
    // layer 1 → place at TOWER_Z + CUBE_HEIGHT
    // ════════════════════════════════════════════════════════════════════════
    for (int layer = 0; layer < 2; ++layer)
    {
        float placeZ = TOWER_Z + layer * CUBE_HEIGHT;

        std::cout << "\n======== CUBE " << (layer + 1) << "/2"
                  << "  –  place Z=" << placeZ << " cm ========" << std::endl;

        // ── HOME ─────────────────────────────────────────────────────────
        std::cout << "--- HOME ---" << std::endl;
        go(dxl,
           deg2rad(HOME_Q1_DEG),
           deg2rad(HOME_Q2_DEG),
           deg2rad(HOME_Q3_DEG),
           GRIPPER_OPEN, 2500);
        gripOpen(dxl);

        // ── SCAN ─────────────────────────────────────────────────────────
        std::cout << "--- SCAN (press ESC to abort) ---" << std::endl;
        float rx, ry, rz;
        bool found = scanCube(camL, camR,
                              stereoMapL_x, stereoMapL_y,
                              stereoMapR_x, stereoMapR_y,
                              Q, robotCamTransform,
                              iLowH, iLowS, iLowV,
                              iHighH, iHighS, iHighV,
                              rx, ry, rz);
        if (!found) {
            std::cerr << "[ERROR] Could not detect cube " << (layer+1) << ". Aborting.\n";
            closeRobot(dxl);
            camL.release(); camR.release();
            cv::destroyAllWindows();
            return 1;
        }

        // ── PICK ─────────────────────────────────────────────────────────
        std::cout << "--- PICK ---" << std::endl;

        std::cout << "[PICK] Approach above cube\n";
        if (!goXYZ(dxl, rx, ry, rz + CLEARANCE, GRIPPER_OPEN,  L1, L2, L3)) return 1;

        std::cout << "[PICK] Descend to cube\n";
        if (!goXYZ(dxl, rx, ry, rz,             GRIPPER_OPEN,  L1, L2, L3)) return 1;

        std::cout << "[PICK] Close gripper\n";
        gripClose(dxl);

        std::cout << "[PICK] Lift\n";
        if (!goXYZ(dxl, rx, ry, rz + CLEARANCE, GRIPPER_CLOSE, L1, L2, L3)) return 1;

        // ── PLACE ────────────────────────────────────────────────────────
        std::cout << "--- PLACE (layer " << layer << ", Z=" << placeZ << ") ---" << std::endl;

        std::cout << "[PLACE] Move above tower\n";
        if (!goXYZ(dxl, TOWER_X, TOWER_Y, placeZ + CLEARANCE, GRIPPER_CLOSE, L1, L2, L3)) return 1;

        std::cout << "[PLACE] Descend onto tower\n";
        if (!goXYZ(dxl, TOWER_X, TOWER_Y, placeZ,             GRIPPER_CLOSE, L1, L2, L3)) return 1;

        std::cout << "[PLACE] Release\n";
        gripOpen(dxl);

        std::cout << "[PLACE] Retract\n";
        if (!goXYZ(dxl, TOWER_X, TOWER_Y, placeZ + CLEARANCE, GRIPPER_OPEN,  L1, L2, L3)) return 1;
    }

    // ════════════════════════════════════════════════════════════════════════
    std::cout << "\n======== TOWER COMPLETE – returning home ========" << std::endl;

    go(dxl,
       deg2rad(HOME_Q1_DEG),
       deg2rad(HOME_Q2_DEG),
       deg2rad(HOME_Q3_DEG),
       GRIPPER_OPEN, 2000);

    closeRobot(dxl);
    camL.release();
    camR.release();
    cv::destroyAllWindows();
    return 0;
}
