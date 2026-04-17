/*
 * pickAndPlace_tower2_contours.cpp  –  N-cube tower pick & place
 *
 * KEY CHANGES vs. pickAndPlace_tower2.cpp
 * ────────────────────────────────────────
 * 1. Detection uses findContours + image moments (no single-blob approach).
 *
 * 2. SINGLE UP-FRONT SCAN  ←  the main fix
 *    scanAllCubes() is called ONCE before the tower loop starts.
 *    It waits until N_STABLE consecutive frames all see at least
 *    NUM_CUBES blobs, then freezes the full sorted list of 3-D
 *    positions.  Each layer iteration picks position[layer] from that
 *    fixed list, so the robot never re-detects a cube it already placed.
 *
 *  findContoursAndCentroids()  (helper)
 *   1. HSV threshold
 *   2. Morphological open/close
 *   3. cv::findContours  → contours + hierarchy
 *   4. cv::moments per contour  → mass-centre mc[i]
 *   5. Filter by area > AREA_THRESHOLD
 *   6. Sort by area descending
 *
 *  main()
 *   • Calls scanAllCubes() once → vector<RobotPos> cubePositions
 *   • Tower loop iterates cubePositions[layer] directly — no re-scan.
 */

#include <chrono>
#include <thread>
#include <iostream>
#include <cstdlib>
#include <ctime>
#include <algorithm>   // std::sort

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
#define AREA_THRESHOLD           1000   // px² – contours smaller than this are noise
#define FPS                      30.0

// ── robot ─────────────────────────────────────────────────────────────────────
#define ROBOT_PORT_NAME  "/dev/ttyUSB0"
#define ROBOT_PROTOCOL   2.0
#define ROBOT_BAUDRATE   1000000
#define ROBOT_L1   3.0f
#define ROBOT_L2   7.0f
#define ROBOT_L3  11.0f

// Home / scan pose
#define HOME_Q1_DEG    0.0f
#define HOME_Q2_DEG    0.0f
#define HOME_Q3_DEG    0.0f
#define GRIPPER_OPEN   -60.0f
#define GRIPPER_CLOSE   20.0f
#define GRIPPER_REPEAT    5
#define GRIPPER_REPEAT_MS 200

// Tower deposit position in robot frame [cm]
#define TOWER_X      15.0f
#define TOWER_Y       0.0f
#define TOWER_Z       1.5f    // bottom layer height
#define CUBE_HEIGHT   3.5f    // edge length [cm]

// Vertical clearance [cm]
#define CLEARANCE  5.0f

// Stability threshold [frames]
#define N_STABLE 5

// Number of cubes to pick (= tower height)
#define NUM_CUBES 2

// Settle times [ms]
#define MOVE_MS 1500
#define GRIP_MS  800

// ── blob detected in one camera view ─────────────────────────────────────────
struct CubeBlob {
    cv::Point2f centre;               // mass centre in pixels
    double      area;                 // contour area in px²
    std::vector<cv::Point> contour;
};

// ── final 3-D position in the robot frame [cm] ───────────────────────────────
struct RobotPos {
    float x, y, z;
};

// ─────────────────────────────────────────────────────────────────────────────
// findContoursAndCentroids
//
//  Given an already-undistorted/remapped BGR frame, performs:
//   • HSV threshold
//   • morphological open + close
//   • findContours (CV_RETR_TREE + CV_CHAIN_APPROX_SIMPLE)
//   • moments → mass centres
//   • area filtering
//  Returns a vector of CubeBlob, one per detected cube-sized blob,
//  sorted by area (largest first).
//
//  The thresholded binary image is also written to `thresOut` so the
//  caller can display it.
// ─────────────────────────────────────────────────────────────────────────────
static std::vector<CubeBlob>
findContoursAndCentroids(const cv::Mat& frame,
                         cv::Mat& thresOut,
                         int iLowH,  int iLowS,  int iLowV,
                         int iHighH, int iHighS, int iHighV)
{
    // 1. HSV threshold ────────────────────────────────────────────────────────
    cv::Mat frameHSV;
    cv::cvtColor(frame, frameHSV, cv::COLOR_BGR2HSV);
    cv::inRange(frameHSV,
                cv::Scalar(iLowH,  iLowS,  iLowV),
                cv::Scalar(iHighH, iHighS, iHighV),
                thresOut);

    // 2. Morphological open (remove small noise) then close (fill holes) ──────
    cv::Mat structElem = cv::getStructuringElement(
        cv::MORPH_ELLIPSE,
        cv::Size(STRUCTURAL_ELEMENTS_SIZE, STRUCTURAL_ELEMENTS_SIZE));

    cv::erode (thresOut, thresOut, structElem);
    cv::dilate(thresOut, thresOut, structElem);
    cv::dilate(thresOut, thresOut, structElem);
    cv::erode (thresOut, thresOut, structElem);

    // 3. findContours ─────────────────────────────────────────────────────────
    std::vector<std::vector<cv::Point>> contours;
    std::vector<cv::Vec4i>              hierarchy;

    cv::findContours(thresOut, contours, hierarchy,
                     cv::RETR_TREE,           // full hierarchy
                     cv::CHAIN_APPROX_SIMPLE, // compact representation
                     cv::Point(0, 0));

    // 4. Moments → mass centres ───────────────────────────────────────────────
    std::vector<cv::Moments> mu(contours.size());
    for (int i = 0; i < (int)contours.size(); ++i)
        mu[i] = cv::moments(contours[i], false);

    std::vector<cv::Point2f> mc(contours.size());
    for (int i = 0; i < (int)contours.size(); ++i)
        mc[i] = cv::Point2f(static_cast<float>(mu[i].m10 / mu[i].m00),
                            static_cast<float>(mu[i].m01 / mu[i].m00));

    // 5. Filter by area and build result list ─────────────────────────────────
    std::vector<CubeBlob> blobs;
    for (int i = 0; i < (int)contours.size(); ++i)
    {
        double area = mu[i].m00;          // m00 = area for binary image
        if (area < AREA_THRESHOLD)
            continue;                     // too small → noise

        // Sanity-check: centre must be inside the image
        if (!std::isfinite(mc[i].x) || !std::isfinite(mc[i].y))
            continue;

        CubeBlob b;
        b.centre  = mc[i];
        b.area    = area;
        b.contour = contours[i];
        blobs.push_back(b);
    }

    // 6. Sort largest blob first (biggest area = most confident detection) ────
    std::sort(blobs.begin(), blobs.end(),
              [](const CubeBlob& a, const CubeBlob& b){
                  return a.area > b.area;
              });

    return blobs;
}

// ── helpers (identical to original) ──────────────────────────────────────────

static void wait(int ms)
{
    std::this_thread::sleep_for(std::chrono::milliseconds(ms));
}

static void gripOpen(DynamixelHandler& dxl)
{
    std::cout << "  [GRIP] OPEN  (sending " << GRIPPER_REPEAT << " times)" << std::endl;
    for (int i = 0; i < GRIPPER_REPEAT; ++i) { openGripper(dxl);  wait(GRIPPER_REPEAT_MS); }
}

static void gripClose(DynamixelHandler& dxl)
{
    std::cout << "  [GRIP] CLOSE (sending " << GRIPPER_REPEAT << " times)" << std::endl;
    for (int i = 0; i < GRIPPER_REPEAT; ++i) { closeGripper(dxl); wait(GRIPPER_REPEAT_MS); }
}

static void go(DynamixelHandler& dxl,
               float q1, float q2, float q3, float grip,
               int ms = MOVE_MS)
{
    std::cout << "  [MOVE] q=(" << q1 << ", " << q2 << ", " << q3
              << ")  grip=" << grip << std::endl;
    moveJoint(dxl, q1, q2, q3, grip);
    wait(ms);
}

static bool goXYZ(DynamixelHandler& dxl,
                  float x, float y, float z, float grip,
                  float L1, float L2, float L3,
                  int ms = MOVE_MS)
{
    std::vector<float> qi = computeInverseKinematics(x-2, y*2.5f, z-3, L1, L2, L3);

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

// ─────────────────────────────────────────────────────────────────────────────
// scanAllCubes  –  called ONCE before the tower loop
//
//  Keeps grabbing frames until N_STABLE consecutive frames EACH contain
//  at least NUM_CUBES blobs.  On those stable frames, the position of
//  every blob (index 0 … NUM_CUBES-1) is accumulated independently.
//  The final averaged robot-frame positions are returned in `positions`,
//  sorted by blob area descending (same order every frame).
//
//  Because the entire list is captured before any motion starts, the
//  robot loop can simply index positions[layer] and will never revisit
//  an already-placed cube.
// ─────────────────────────────────────────────────────────────────────────────
static bool scanAllCubes(
        cv::VideoCapture& camL, cv::VideoCapture& camR,
        const cv::Mat& stereoMapL_x, const cv::Mat& stereoMapL_y,
        const cv::Mat& stereoMapR_x, const cv::Mat& stereoMapR_y,
        const cv::Mat& Q, const cv::Mat& robotCamTransform,
        int iLowH, int iLowS, int iLowV,
        int iHighH, int iHighS, int iHighV,
        std::vector<RobotPos>& positions)
{
    cv::Mat imgTmp;
    camL.read(imgTmp);
    cv::Mat imgLinesL = cv::Mat::zeros(imgTmp.size(), CV_8UC3);
    cv::Mat imgLinesR = cv::Mat::zeros(imgTmp.size(), CV_8UC3);

    // Per-blob running sums (indices 0 … NUM_CUBES-1)
    std::vector<double> sumX(NUM_CUBES, 0.0);
    std::vector<double> sumY(NUM_CUBES, 0.0);
    std::vector<double> sumZ(NUM_CUBES, 0.0);
    int stableCount = 0;

    cv::RNG rng(42);

    // Fixed colours per cube index so the display is consistent frame-to-frame
    std::vector<cv::Scalar> blobColours;
    for (int i = 0; i < NUM_CUBES; ++i)
        blobColours.push_back(cv::Scalar(rng.uniform(50,255),
                                         rng.uniform(50,255),
                                         rng.uniform(50,255)));

    while (true)
    {
        cv::Mat frameL, frameR, niceL, niceR;
        if (!camL.read(frameL) || !camR.read(frameR)) {
            std::cerr << "[WARNING] Frame grab failed\n";
            return false;
        }

        cv::remap(frameL, niceL, stereoMapL_x, stereoMapL_y,
                  cv::INTER_LANCZOS4, cv::BORDER_CONSTANT, 0);
        cv::remap(frameR, niceR, stereoMapR_x, stereoMapR_y,
                  cv::INTER_LANCZOS4, cv::BORDER_CONSTANT, 0);

        cv::Mat thresL, thresR;
        std::vector<CubeBlob> blobsL =
            findContoursAndCentroids(niceL, thresL,
                                     iLowH, iLowS, iLowV, iHighH, iHighS, iHighV);
        std::vector<CubeBlob> blobsR =
            findContoursAndCentroids(niceR, thresR,
                                     iLowH, iLowS, iLowV, iHighH, iHighS, iHighV);

        // ── Draw all contours ─────────────────────────────────────────────────
        cv::Mat dispL, dispR;
        cv::cvtColor(thresL, dispL, cv::COLOR_GRAY2BGR);
        cv::cvtColor(thresR, dispR, cv::COLOR_GRAY2BGR);

        for (int i = 0; i < (int)blobsL.size(); ++i) {
            cv::Scalar col = (i < NUM_CUBES) ? blobColours[i]
                                             : cv::Scalar(128,128,128);
            std::vector<std::vector<cv::Point>> tmp = { blobsL[i].contour };
            cv::drawContours(dispL, tmp, 0, col, 2);
            cv::circle(dispL, blobsL[i].centre, 5, col, cv::FILLED);
            cv::putText(dispL, "C" + std::to_string(i),
                        blobsL[i].centre + cv::Point2f(6, 0),
                        cv::FONT_HERSHEY_SIMPLEX, 0.5, col, 1);
        }
        for (int i = 0; i < (int)blobsR.size(); ++i) {
            cv::Scalar col = (i < NUM_CUBES) ? blobColours[i]
                                             : cv::Scalar(128,128,128);
            std::vector<std::vector<cv::Point>> tmp = { blobsR[i].contour };
            cv::drawContours(dispR, tmp, 0, col, 2);
            cv::circle(dispR, blobsR[i].centre, 5, col, cv::FILLED);
            cv::putText(dispR, "C" + std::to_string(i),
                        blobsR[i].centre + cv::Point2f(6, 0),
                        cv::FONT_HERSHEY_SIMPLEX, 0.5, col, 1);
        }

        // ── Check we can see all NUM_CUBES blobs in both views ────────────────
        bool allVisible = ((int)blobsL.size() >= NUM_CUBES &&
                           (int)blobsR.size() >= NUM_CUBES);

        if (allVisible)
        {
            // Triangulate EACH blob independently and accumulate
            for (int i = 0; i < NUM_CUBES; ++i)
            {
                int xL = static_cast<int>(blobsL[i].centre.x);
                int yL = static_cast<int>(blobsL[i].centre.y);
                int xR = static_cast<int>(blobsR[i].centre.x);
                int yR = static_cast<int>(blobsR[i].centre.y);

                double x3d, y3d, z3d;
                findObject3DPosition(xR, yR, xL, yL, thresL, Q, x3d, y3d, z3d);
                sumX[i] += x3d;
                sumY[i] += y3d;
                sumZ[i] += z3d;

                // Yellow cross on the selected blobs
                cv::drawMarker(dispL, cv::Point(xL, yL),
                               cv::Scalar(0,255,255), cv::MARKER_CROSS, 15, 2);
                cv::drawMarker(dispR, cv::Point(xR, yR),
                               cv::Scalar(0,255,255), cv::MARKER_CROSS, 15, 2);
            }
            stableCount++;
        }
        else
        {
            // Not enough blobs visible → reset and try again
            std::fill(sumX.begin(), sumX.end(), 0.0);
            std::fill(sumY.begin(), sumY.end(), 0.0);
            std::fill(sumZ.begin(), sumZ.end(), 0.0);
            stableCount = 0;
        }

        std::cout << "[SCAN-ALL] blobsL=" << blobsL.size()
                  << "  blobsR=" << blobsR.size()
                  << "  stable=" << stableCount << "/" << N_STABLE << std::endl;

        // ── Display ───────────────────────────────────────────────────────────
        cv::Mat thresCombined, niceCombined;
        cv::hconcat(dispL, dispR, thresCombined);
        cv::imshow("Thresholded + Contours", thresCombined);

        cv::Mat niceLA = niceL + imgLinesL;
        cv::Mat niceRA = niceR + imgLinesR;
        cv::hconcat(niceLA, niceRA, niceCombined);
        cv::imshow("Original", niceCombined);

        char key = (char)cv::waitKey(1000.0 / FPS);
        if (key == 27) {
            std::cout << "[INFO] Aborted by user.\n";
            return false;
        }

        if (stableCount >= N_STABLE)
            break;
    }

    // ── Convert averaged camera positions → robot frame ───────────────────────
    positions.clear();
    for (int i = 0; i < NUM_CUBES; ++i)
    {
        double cubeX = sumX[i] / N_STABLE;
        double cubeY = sumY[i] / N_STABLE;
        double cubeZ = sumZ[i] / N_STABLE;

        cv::Mat_<double> camPt(4, 1);
        camPt(0) = cubeX / 10.0;
        camPt(1) = cubeY / 10.0;
        camPt(2) = cubeZ / 10.0;
        camPt(3) = 1.0;
        cv::Mat_<double> robPt = robotCamTransform * camPt;

        RobotPos p;
        p.x = static_cast<float>(robPt(0));
        p.y = static_cast<float>(robPt(1));
        p.z = static_cast<float>(robPt(2));
        positions.push_back(p);

        std::cout << "[SCAN-ALL] Cube " << i << " robot frame (cm): ("
                  << p.x << ", " << p.y << ", " << p.z << ")" << std::endl;
    }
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

    cv::namedWindow("Original",                cv::WINDOW_NORMAL);
    cv::resizeWindow("Original",               1280, 480);
    cv::namedWindow("Thresholded + Contours",  cv::WINDOW_NORMAL);
    cv::resizeWindow("Thresholded + Contours", 1280, 480);

    // ════════════════════════════════════════════════════════════════════════
    // SINGLE UP-FRONT SCAN
    //  Move to home first so the arm is out of the camera's view, then
    //  freeze the positions of ALL cubes before touching any of them.
    // ════════════════════════════════════════════════════════════════════════
    std::cout << "\n======== HOME before scan ========" << std::endl;
    go(dxl,
       deg2rad(HOME_Q1_DEG),
       deg2rad(HOME_Q2_DEG),
       deg2rad(HOME_Q3_DEG),
       GRIPPER_OPEN, 2500);
    gripOpen(dxl);

    std::cout << "\n======== SCANNING ALL " << NUM_CUBES
              << " CUBES (press ESC to abort) ========" << std::endl;

    std::vector<RobotPos> cubePositions;
    if (!scanAllCubes(camL, camR,
                      stereoMapL_x, stereoMapL_y,
                      stereoMapR_x, stereoMapR_y,
                      Q, robotCamTransform,
                      iLowH, iLowS, iLowV,
                      iHighH, iHighS, iHighV,
                      cubePositions))
    {
        std::cerr << "[ERROR] Could not lock positions for all cubes. Aborting.\n";
        closeRobot(dxl);
        camL.release(); camR.release();
        cv::destroyAllWindows();
        return 1;
    }

    std::cout << "[INFO] All cube positions locked. Starting pick-and-place.\n";

    // ════════════════════════════════════════════════════════════════════════
    // TOWER LOOP  –  no re-scan: use cubePositions[layer] directly
    // ════════════════════════════════════════════════════════════════════════
    for (int layer = 0; layer < NUM_CUBES; ++layer)
    {
        float placeZ = TOWER_Z + layer * CUBE_HEIGHT;
        const RobotPos& pos = cubePositions[layer];   // ← pre-locked position

        std::cout << "\n======== CUBE " << (layer + 1) << "/" << NUM_CUBES
                  << "  target=(" << pos.x << "," << pos.y << "," << pos.z
                  << ")  placeZ=" << placeZ << " ========" << std::endl;

        // ── HOME ─────────────────────────────────────────────────────────
        std::cout << "--- HOME ---" << std::endl;
        go(dxl,
           deg2rad(HOME_Q1_DEG),
           deg2rad(HOME_Q2_DEG),
           deg2rad(HOME_Q3_DEG),
           GRIPPER_OPEN, 2500);
        gripOpen(dxl);

        // ── PICK ─────────────────────────────────────────────────────────
        std::cout << "--- PICK ---" << std::endl;

        std::cout << "[PICK] Approach above cube\n";
        if (!goXYZ(dxl, pos.x, pos.y, pos.z + CLEARANCE, GRIPPER_OPEN,  L1, L2, L3)) return 1;

        std::cout << "[PICK] Descend to cube\n";
        if (!goXYZ(dxl, pos.x, pos.y, pos.z,             GRIPPER_OPEN,  L1, L2, L3)) return 1;

        std::cout << "[PICK] Close gripper\n";
        gripClose(dxl);

        std::cout << "[PICK] Lift\n";
        if (!goXYZ(dxl, pos.x, pos.y, pos.z + CLEARANCE, GRIPPER_CLOSE, L1, L2, L3)) return 1;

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
