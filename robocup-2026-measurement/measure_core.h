#ifndef MEASURE_CORE_H
#define MEASURE_CORE_H

// measure_core.h - core measurement algorithms (owner: member 4 (automation))
//
// Design contract (agreed with the team, 2026 industrial measurement rules):
//   - Pure std C++ (no OpenCV / PCL dependency): builds and tests on any
//     platform - Windows dev machine, OrangePi ARM, CI.
//   - Input cloud: per-object ROI point cloud cropped by member 3 (electrical, PCL pipeline),
//     converted to measure::Vec3. Unit: mm. Frame: camera optical frame.
//   - Guess: coarse priors from the vision teammate (detection box + intrinsics), unit mm,
//     same semantics as the team crc::DetectObj::guess soft prior.
//     kInvalid means "no prior".
//   - CalibParams: intrinsics + camera->table transform from member 3 (electrical) hand-eye
//     calibration. Table frame: origin = table corner that appears top-left
//     in the camera image, +x right, +y down, +z up; unit mm.
//   - MeasureResult: goalA..goalD (mm). valid=false means "cannot measure
//     this frame" - downstream skips invalid frames when averaging over tracks.
//
// Rules reference (2026 national finals, industrial measurement):
//   bolt   (Goal_ID=1): A = thread outer diameter, B = overall length,
//                       center = midpoint of the center axis
//   washer (Goal_ID=2): A = outer diameter, B = inner diameter,
//                       center = midpoint of the center axis
//   static : C/D = x/y of the center's vertical projection on the table
//            plane, in the table frame (origin top-left corner), mm
//   dynamic: C = distance from the projection to the disc center, D = 0

#include <cstdio>
#include <string>
#include <vector>

namespace measure {

constexpr float kInvalid = -1.0f;   // 内部哨兵(无先验);团队契约无 -1 哨兵,
                                     // 胶水边界只写 valid 标志(见 Measurer.cpp)

enum class WorkMode { Static = 0, Dynamic = 1 };

struct Vec3
{
    float x = 0.f, y = 0.f, z = 0.f;
};

using Cloud = std::vector<Vec3>;

// Coarse priors from the vision pipeline (the vision teammate), unit mm.
struct Guess
{
    float a = kInvalid;   // Goal_A prior (bolt diameter / washer outer diameter)
    float b = kInvalid;   // Goal_B prior (bolt length / washer inner diameter)
    float c = kInvalid;   // Goal_C prior
    float d = kInvalid;   // Goal_D prior
};

// Hand-eye calibration from member 3 (electrical).
// R[9] row-major rotation, t[3] translation (mm):  p_table = R * p_camera + t
struct CalibParams
{
    float fx = 0.f, fy = 0.f, cx = 0.f, cy = 0.f;   // intrinsics (pixels)
    float R[9] = { 1.f, 0.f, 0.f, 0.f, 1.f, 0.f, 0.f, 0.f, 1.f };
    float t[3] = { 0.f, 0.f, 0.f };
    float tableWidthMM = 550.f;    // static round: table size (IKEA LACK 0.55m)
    float tableHeightMM = 550.f;
};

// Full measurement result of one target, unit mm, 1-decimal at output time.
struct MeasureResult
{
    float goalA = kInvalid;
    float goalB = kInvalid;
    float goalC = kInvalid;
    float goalD = kInvalid;
    bool valid = false;            // false: this frame cannot be measured
    float rms = 0.f;               // fit residual RMS; 暂未实现(质量门承担其职能,
                                   // 设计_集成C §1/§6;成功路径 note 标注 "rms 未实现")
    std::string note;              // 拒收原因 + 实测偏差 vs 门槛(4b/4c,现场调参用)
    Vec3 center{};                 // 拟合中心(相机系 mm);胶水 toGoalCD 的数据源(设计C §4.3)
};

// ---- API ----
// discCenterTableMM: dynamic mode only - disc center in the table frame
// (provided by the vision side); pass nullptr in static mode.
// Implementations live in measure_fit.h (fitting) — keep this header
// dependency-free for the rest of the team.
MeasureResult MeasureBolt(const Cloud& cloud, const Guess& guess,
                          const CalibParams& calib, WorkMode mode,
                          const Vec3* discCenterTableMM = nullptr);

MeasureResult MeasureWasher(const Cloud& cloud, const Guess& guess,
                            const CalibParams& calib, WorkMode mode,
                            const Vec3* discCenterTableMM = nullptr);

} // namespace measure

#endif
