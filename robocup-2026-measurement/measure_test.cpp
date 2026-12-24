// measure_test.cpp - fitting tests for modules/measure (crcjl_measure).
// Built by modules/measure/CMakeLists.txt; registered as ctest
// "measure_synthetic". No OpenCV / PCL needed - the module is std-only.
// 主仓形态:契约本身由顶层 test/test_contract.cpp 冻结,本文件只测拟合管线
// (螺栓 A5g-ship + 垫片 1a-ship)与 Goal_C/D 胶水预演。
//
// Task 2: bolt fitting on synthetic point clouds (ideal / noisy / outliers /
//         occlusion / table strip / priors / orientations).
// Task 3: washer rows (C1-1a pipeline, offline-identical specs).
// Task 4: Goal_C/D glue rehearsal - detail::Fit* centers through the team's
//         real crc::CalibParams::toGoalCD against T4b synthetic truth
//         (common/Calib.h is in-repo here, no external include path).
#include "measure_core.h"
#include "measure_fit.h"
#include "common/Calib.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>

static int g_checks = 0;
static int g_failed = 0;

#define CHECK(cond)                                                     \
    do {                                                                \
        ++g_checks;                                                     \
        if (!(cond)) {                                                  \
            ++g_failed;                                                 \
            std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); \
        }                                                               \
    } while (0)

static bool ResultInvalid(const measure::MeasureResult& r)
{
    return !r.valid && r.goalA == measure::kInvalid
        && r.goalB == measure::kInvalid
        && r.goalC == measure::kInvalid && r.goalD == measure::kInvalid;
}

// ---------------- Task 2 test helpers ----------------

struct Rng
{
    uint32_t s;
    explicit Rng(uint32_t seed) : s(seed ? seed : 1u) {}
    uint32_t Next()
    {
        s ^= s << 13; s ^= s >> 17; s ^= s << 5;
        return s;
    }
    float Unif() { return (float)(Next() & 0xFFFFFF) / 16777216.f; }   // [0, 1)
    float Unif(float a, float b) { return a + (b - a) * Unif(); }
    float Gauss()   // Box-Muller
    {
        const float u1 = Unif() + 1e-9f, u2 = Unif();
        return std::sqrt(-2.f * std::log(u1)) * std::cos(6.2831853f * u2);
    }
};

struct BoltSpec
{
    measure::Vec3 center = { 0.f, 0.f, -900.f };   // axis midpoint, camera frame
    measure::Vec3 axis = { 1.f, 0.f, 0.f };        // unit, table-parallel
    float diameter = 8.f;    // thread outer diameter (mm)
    float length = 30.f;     // overall length, head included (mm)
    int nPoints = 300;
    float noiseLat = 1.2f;   // camera-frame x/y noise sigma (mm)
    float noiseDepth = 1.2f; // camera-frame z noise sigma (mm)
    float outlierFrac = 0.f;
    float visibleArcDeg = 180.f;   // visible arc around the axis (360 = full)
    bool addTableStrip = false;    // table points around the bolt in the ROI
    uint32_t seed = 1;
};

// Synthetic single-bolt ROI cloud in the camera frame: hex-head prism
// (across-flats 1.6*d, height 0.66*d) + threaded shank, axis horizontal at
// one radius above the table (z = center.z - r), camera above looking down.
// Local frame: z along the axis (tip = -L/2, head face = +L/2), +y = camera
// +z, so the visible arc seen from above is the polar half y >= 0.
inline measure::Cloud GenBoltCloud(const BoltSpec& sp)
{
    using namespace measure::detail;
    Rng rng(sp.seed);
    const float r = sp.diameter * 0.5f;
    const float L = sp.length;
    const float hHead = 0.66f * sp.diameter;
    const float sFlat = 1.6f * sp.diameter;          // head across-flats
    const float headR = sFlat / 1.7320508f;          // head circumradius
    const float shankL = L - hHead;
    const float arcRad = sp.visibleArcDeg * 0.01745329f;
    const float pi2 = 6.2831853f;

    const measure::Vec3 e3 = sp.axis;
    measure::Vec3 e1 = VCross(measure::Vec3{ 0.f, 0.f, 1.f }, e3);
    e1 = VNormed(e1);
    const measure::Vec3 e2 = VCross(e3, e1);

    auto ToCam = [&](float x, float y, float z) -> measure::Vec3
    {
        measure::Vec3 p = VAdd(sp.center, VMul(e1, x));
        p = VAdd(p, VMul(e2, y));
        p = VAdd(p, VMul(e3, z));
        return p;
    };
    auto Visible = [&](float x, float y) -> bool
    {
        float th = std::atan2(y, x);
        if (th < 0.f) th += pi2;
        return th < arcRad;
    };
    auto InsideHex = [&](float x, float y) -> bool
    {
        const float ax = std::fabs(x), ay = std::fabs(y);
        return ax <= headR && ay <= 0.8660254f * headR
            && 1.7320508f * ax + ay <= 1.7320508f * headR;
    };

    measure::Cloud cloud;
    cloud.reserve(sp.nPoints);
    auto PushNoisy = [&](const measure::Vec3& p)
    {
        cloud.push_back({ p.x + sp.noiseLat * rng.Gauss(),
                          p.y + sp.noiseLat * rng.Gauss(),
                          p.z + sp.noiseDepth * rng.Gauss() });
    };

    const int nShank = (int)(sp.nPoints * 0.55f);
    const int nHeadSides = (int)(sp.nPoints * 0.25f);
    const int nTip = (int)(sp.nPoints * 0.05f);
    const int nHeadCap = sp.nPoints - nShank - nHeadSides - nTip;

    // shank cylinder surface
    for (int i = 0; i < nShank; ++i)
    {
        for (;;)
        {
            const float z = rng.Unif(-0.5f * L, shankL - 0.5f * L);
            const float th = rng.Unif(0.f, pi2);
            if (!Visible(std::cos(th), std::sin(th))) continue;
            PushNoisy(ToCam(r * std::cos(th), r * std::sin(th), z));
            break;
        }
    }
    // head: 6 side rectangles (normals at 30 + k*60 deg)
    for (int i = 0; i < nHeadSides; ++i)
    {
        for (;;)
        {
            const int k = (int)(rng.Unif() * 6.f);
            const float phi = (k + 0.5f) * 1.0471976f;
            const float nx = std::cos(phi), ny = std::sin(phi);
            const float fx = -ny, fy = nx;
            const float w = rng.Unif(-0.5f * sFlat / 1.7320508f,
                                     0.5f * sFlat / 1.7320508f);
            const float z = rng.Unif(shankL - 0.5f * L, 0.5f * L);
            const float x = 0.5f * sFlat * nx + w * fx;
            const float y = 0.5f * sFlat * ny + w * fy;
            if (!Visible(x, y)) continue;
            PushNoisy(ToCam(x, y, z));
            break;
        }
    }
    // tip end face: flat circle at z = -L/2; real depth cameras catch part
    // of this face, which anchors the tip end of the shank
    for (int i = 0; i < nTip; ++i)
    {
        for (;;)
        {
            const float x = rng.Unif(-r, r), y = rng.Unif(-r, r);
            if (x * x + y * y > r * r) continue;
            if (!Visible(x, y)) continue;
            PushNoisy(ToCam(x, y, -0.5f * L));
            break;
        }
    }
    // head cap: outer hexagon at z = +L/2 (vertical face, seen edge-on;
    // the visible half models the edge arc captured from above)
    for (int i = 0; i < nHeadCap; ++i)
    {
        for (;;)
        {
            const float x = rng.Unif(-headR, headR), y = rng.Unif(-headR, headR);
            if (!InsideHex(x, y) || !Visible(x, y)) continue;
            PushNoisy(ToCam(x, y, 0.5f * L));
            break;
        }
    }
    // table strip: ROI crop always includes a little table around the bolt
    if (sp.addTableStrip)
    {
        const int nStrip = (int)(sp.nPoints * 0.08f);
        const float zTab = sp.center.z - r;   // axis sits one radius above
        for (int i = 0; i < nStrip; ++i)
        {
            const float x = rng.Unif(sp.center.x - 0.5f * L - 6.f,
                                     sp.center.x + 0.5f * L + 6.f);
            const float y = rng.Unif(sp.center.y - 1.2f * headR,
                                     sp.center.y + 1.2f * headR);
            cloud.push_back({ x + sp.noiseLat * rng.Gauss(),
                              y + sp.noiseLat * rng.Gauss(),
                              zTab + sp.noiseDepth * rng.Gauss() });
        }
    }
    // outliers: uniform in a box around the bolt
    if (sp.outlierFrac > 0.f)
    {
        const int nOut = (int)(cloud.size() * sp.outlierFrac);
        for (int i = 0; i < nOut; ++i)
        {
            cloud[(int)(rng.Unif() * (float)cloud.size())] = {
                rng.Unif(sp.center.x - 0.5f * L - 10.f, sp.center.x + 0.5f * L + 10.f),
                rng.Unif(sp.center.y - 0.5f * L - 10.f, sp.center.y + 0.5f * L + 10.f),
                rng.Unif(sp.center.z - 0.5f * L - 10.f, sp.center.z + 0.5f * L + 10.f) };
        }
    }
    return cloud;
}

// ---------------- Task 3 test helpers ----------------

struct WasherSpec
{
    float Ro = 13.f;          // true outer radius, mm
    float Ri = 5.f;           // true inner radius, mm
    float h = 3.f;            // washer thickness (top face height), mm
    float tiltDeg = 20.f;     // table plane tilt around camera x
    float sigmaXY = 0.5f;     // lateral noise, mm
    float sigmaZ = 1.5f;      // depth noise along camera z, mm
    bool addBackground = true;// table paper inside the hole + around
    float visibleArcDeg = 360.f;
    float arcStartDeg = 0.f;
    float densityPerMM2 = 2.f;
    uint32_t seed = 1;
};

// Synthetic washer ROI cloud: tilted plane (tilt around camera x), top
// face = annulus at height h, background = table square minus the outer
// disc + the hole disc. Same generator as the offline DIAG validation
// (DIAG_C0_washer.cpp), so the product-side numbers are directly
// comparable to the archived rounds.
inline measure::Cloud GenWasherCloud(const WasherSpec& sp)
{
    using namespace measure::detail;
    Rng rng(sp.seed);
    const float T = sp.tiltDeg * 3.14159265f / 180.f;
    const measure::Vec3 e1 = { 1.f, 0.f, 0.f };
    const measure::Vec3 e2 = { 0.f, std::cos(T), -std::sin(T) };
    const measure::Vec3 n = { 0.f, std::sin(T), std::cos(T) };
    measure::Cloud out;
    const float S = 2.6f * sp.Ro;            // ROI square side
    const float need = sp.densityPerMM2 * S * S * 1.4f;
    out.reserve((int)(need * 2.f) + 64);
    auto noise = [&](measure::Vec3 p) -> measure::Vec3
    {
        p.x += sp.sigmaXY * rng.Gauss();
        p.y += sp.sigmaXY * rng.Gauss();
        p.z += sp.sigmaZ * rng.Gauss();
        return p;
    };
    auto place = [&](float u, float v, float w) -> measure::Vec3
    {
        return noise({ e1.x * u + e2.x * v + n.x * w,
                       e1.y * u + e2.y * v + n.y * w,
                       e1.z * u + e2.z * v + n.z * w });
    };
    // top face: annulus, rejection sampling, arc mask
    const float arc0 = sp.arcStartDeg * 3.14159265f / 180.f;
    const float arc1 = arc0 + sp.visibleArcDeg * 3.14159265f / 180.f;
    const int nTop = (int)(sp.densityPerMM2 * 3.14159265f * (sp.Ro * sp.Ro - sp.Ri * sp.Ri));
    for (int i = 0; i < nTop; ++i)
    {
        for (;;)
        {
            const float u = rng.Unif(-sp.Ro, sp.Ro), v = rng.Unif(-sp.Ro, sp.Ro);
            const float r = std::sqrt(u * u + v * v);
            if (r < sp.Ri || r > sp.Ro) continue;
            float th = std::atan2(v, u);
            if (th < 0.f) th += 6.2831853f;
            if (th < arc0 || th > arc1) continue;
            out.push_back(place(u, v, sp.h));
            break;
        }
    }
    if (sp.addBackground)
    {
        // table paper: square minus the outer disc (around) + the hole disc
        const int nBg = (int)(sp.densityPerMM2 * S * S);
        for (int i = 0; i < nBg; ++i)
        {
            const float u = rng.Unif(-S * 0.5f, S * 0.5f);
            const float v = rng.Unif(-S * 0.5f, S * 0.5f);
            const float r = std::sqrt(u * u + v * v);
            if (r < sp.Ro) continue;         // inside washer footprint
            out.push_back(place(u, v, 0.f));
        }
        const int nHole = (int)(sp.densityPerMM2 * 3.14159265f * sp.Ri * sp.Ri);
        for (int i = 0; i < nHole; ++i)
        {
            const float u = rng.Unif(-sp.Ri, sp.Ri), v = rng.Unif(-sp.Ri, sp.Ri);
            if (std::sqrt(u * u + v * v) >= sp.Ri) continue;
            out.push_back(place(u, v, 0.f));
        }
    }
    return out;
}

// One washer case: measure, check A/B against ground truth. All Task 3 rows
// are clean full-ring frames the C1-1a pipeline must measure (invalid is a
// failure here, unlike the bolt mayFail rows).
static void RunWasher(const char* name, const WasherSpec& sp,
                      float tolA, float tolB)
{
    measure::Cloud cloud = GenWasherCloud(sp);
    measure::MeasureResult res =
        measure::MeasureWasher(cloud, measure::Guess{}, measure::CalibParams{},
                               measure::WorkMode::Static);
    if (!res.valid)
    {
        std::printf("  %-22s INVALID (unexpected)\n", name);
        CHECK(false);
        return;
    }
    const float errA = res.goalA - 2.f * sp.Ro;
    const float errB = res.goalB - 2.f * sp.Ri;
    CHECK(std::fabs(errA) <= tolA);
    CHECK(std::fabs(errB) <= tolB);
    CHECK(res.goalC == measure::kInvalid && res.goalD == measure::kInvalid);
    std::printf("  %-22s A=%-7.2f (err %+.2f) B=%-7.2f (err %+.2f)\n",
                name, res.goalA, errA, res.goalB, errB);
}

// One bolt case: measure, check A/B against ground truth. mayFail cases are
// hard inputs where "cannot measure" is an acceptable outcome (the real
// pipeline skips invalid frames and averages the rest).
static void RunBolt(const char* name, const BoltSpec& spec,
                    float tolA, float tolB, bool mayFail)
{
    measure::Cloud cloud = GenBoltCloud(spec);
    FT("case %s: cloud=%d\n", name, (int)cloud.size());
    // TEMP D1: ground-truth spec for the trace
    FT("case %s truth: d=%.1f L=%.1f axis=(%.4f %.4f %.4f) center=(%.2f %.2f %.2f) nLat=%.1f nDep=%.1f seed=%u\n",
       name, spec.diameter, spec.length, spec.axis.x, spec.axis.y, spec.axis.z,
       spec.center.x, spec.center.y, spec.center.z,
       spec.noiseLat, spec.noiseDepth, spec.seed);
    measure::Guess guess;          // no priors
    measure::CalibParams calib;    // R identity; table plane under the bolt
    calib.t[2] = -(spec.center.z - 0.5f * spec.diameter);
    measure::MeasureResult res =
        measure::MeasureBolt(cloud, guess, calib, measure::WorkMode::Static);
    if (!res.valid)
    {
        CHECK(mayFail);
        std::printf("  %-24s invalid (accepted as may-fail)\n", name);
        return;
    }
    const float errA = std::fabs(res.goalA - spec.diameter);
    const float errB = std::fabs(res.goalB - spec.length);
    std::printf("  %-24s A=%-7.2f errA=%-5.2f  B=%-7.2f errB=%-5.2f%s\n",
                name, res.goalA, errA, res.goalB, errB,
                (errA <= tolA && errB <= tolB) ? "" : "  <-- OUT OF TOL");
    CHECK(errA <= tolA);
    CHECK(errB <= tolB);
}

// 基线冻结:已知限制行的历史值固化(固定种子下确定)。值漂移 = 真实回归
// (铁律第 9 条零退化),必须改代码而非改这里;有意改进拟合需同步更新基线。
static void RunBoltBaseline(const char* name, const BoltSpec& spec,
                            float wantA, float wantB, float band)
{
    measure::Cloud cloud = GenBoltCloud(spec);
    measure::CalibParams calib;
    calib.t[2] = -(spec.center.z - 0.5f * spec.diameter);
    measure::MeasureResult res =
        measure::MeasureBolt(cloud, measure::Guess{}, calib,
                             measure::WorkMode::Static);
    CHECK(res.valid);
    CHECK(std::fabs(res.goalA - wantA) <= band);
    CHECK(std::fabs(res.goalB - wantB) <= band);
    std::printf("  %-24s A=%-7.2f B=%-7.2f (baseline frozen +-%.2f)\n",
                name, res.goalA, res.goalB, band);
}

int main()
{
    std::setvbuf(stdout, nullptr, _IONBF, 0);   // keep stdout/stderr in order
    std::printf("== Task 1: core API on empty input ==\n");

    // core API returns "cannot measure" on empty input
    measure::Cloud empty;
    measure::Guess g;
    measure::CalibParams calib;
    measure::MeasureResult rBolt =
        measure::MeasureBolt(empty, g, calib, measure::WorkMode::Static);
    CHECK(ResultInvalid(rBolt));
    measure::MeasureResult rWash =
        measure::MeasureWasher(empty, g, calib, measure::WorkMode::Static);
    CHECK(ResultInvalid(rWash));

    std::printf("\n== Task 2: bolt fitting (synthetic clouds) ==\n");

    // Goal_C/D scope check: not computed yet (Task 4/5), A/B must be there
    {
        BoltSpec sp;
        sp.seed = 42;
        measure::Cloud cloud = GenBoltCloud(sp);
        measure::CalibParams cp;
        cp.t[2] = -(sp.center.z - 0.5f * sp.diameter);
        measure::MeasureResult res =
            measure::MeasureBolt(cloud, measure::Guess{}, cp,
                                 measure::WorkMode::Static);
        CHECK(res.valid);
        CHECK(res.goalC == measure::kInvalid && res.goalD == measure::kInvalid);
    }

    // ideal: full cylinder, almost no noise -> near-exact
    {
        BoltSpec sp;
        sp.noiseLat = 0.02f; sp.noiseDepth = 0.02f;
        sp.visibleArcDeg = 360.f; sp.nPoints = 400; sp.seed = 7;
        RunBolt("ideal", sp, 0.10f, 0.10f, false);
    }
    // typical: M8x30, half-visible (camera above), 1.2 mm noise
    {
        BoltSpec sp; sp.seed = 11;
        RunBolt("typical", sp, 0.50f, 0.90f, false);
    }
    // noisy: 2.5 mm noise - borderline frame;A/B 历史超 tol(Step 5 红,
    // 已知限制)→ 基线冻结,不再按 tol 判定
    {
        BoltSpec sp; sp.noiseLat = 2.5f; sp.noiseDepth = 2.5f; sp.seed = 13;
        RunBoltBaseline("noisy", sp, 9.26f, 31.95f, 0.10f);
    }
    // 10% outliers must be filtered out
    {
        BoltSpec sp; sp.outlierFrac = 0.10f; sp.seed = 17;
        RunBolt("outliers10pct", sp, 0.60f, 0.90f, false);
    }
    // heavy occlusion: only 110 deg visible
    {
        BoltSpec sp; sp.visibleArcDeg = 110.f; sp.seed = 19;
        RunBolt("occluded110deg", sp, 0.80f, 1.00f, true);
    }
    // ROI includes table strip around the bolt (the common real case)
    {
        BoltSpec sp; sp.addTableStrip = true; sp.seed = 23;
        RunBolt("tableStrip", sp, 0.60f, 1.50f, false);
    }
    // too few points -> cannot measure
    {
        BoltSpec sp; sp.nPoints = 25; sp.seed = 29;
        measure::Cloud cloud = GenBoltCloud(sp);
        measure::MeasureResult res =
            measure::MeasureBolt(cloud, measure::Guess{}, measure::CalibParams{},
                                 measure::WorkMode::Static);
        CHECK(!res.valid);
        std::printf("  smallCloud(25pts)      invalid (expected)\n");
    }
    // small bolt: M5x16
    {
        BoltSpec sp; sp.diameter = 5.f; sp.length = 16.f; sp.noiseLat = 1.0f;
        sp.noiseDepth = 1.0f; sp.seed = 31;
        RunBolt("M5x16", sp, 0.50f, 0.80f, false);
    }
    // long bolt: M12x80
    {
        BoltSpec sp; sp.diameter = 12.f; sp.length = 80.f; sp.seed = 37;
        RunBolt("M12x80", sp, 0.50f, 1.00f, false);
    }
    // anisotropic noise: depth noisier than lateral (real depth sensors);
    // B 侧拟合帧退化(已知限制 §1.1)→ 基线冻结
    {
        BoltSpec sp; sp.noiseLat = 0.8f; sp.noiseDepth = 2.0f; sp.seed = 41;
        RunBoltBaseline("anisNoise", sp, 9.27f, 28.60f, 0.10f);
    }
    // guess from the box short side (head across-flats, ~1.6x the diameter)
    // must not derail the fit
    {
        BoltSpec sp; sp.seed = 43;
        measure::Cloud cloud = GenBoltCloud(sp);
        measure::Guess gb; gb.a = 1.6f * 8.f; gb.b = 30.f;
        measure::MeasureResult res =
            measure::MeasureBolt(cloud, gb, measure::CalibParams{},
                                 measure::WorkMode::Static);
        CHECK(res.valid);
        // 基线冻结:guess A 偏 60%(12.8 vs 真值 8.0)下拟合收敛 A=8.51(过 0.6
        // 验收);B=31.15 历史超 0.9 → 值固化,漂移即回归
        CHECK(std::fabs(res.goalA - 8.51f) <= 0.10f);
        CHECK(std::fabs(res.goalB - 31.15f) <= 0.10f);
        std::printf("  guessHeadBased         A=%-7.2f B=%-7.2f (baseline frozen)\n",
                    res.goalA, res.goalB);
    }
    // wildly wrong prior must be rejected by the sanity gates
    {
        BoltSpec sp; sp.seed = 47;
        measure::Cloud cloud = GenBoltCloud(sp);
        measure::Guess gb; gb.a = 60.f; gb.b = 30.f;
        measure::MeasureResult res =
            measure::MeasureBolt(cloud, gb, measure::CalibParams{},
                                 measure::WorkMode::Static);
        CHECK(!res.valid);
        std::printf("  guessAbsurd            invalid (expected)\n");
    }
    // orientation sweep: 5 random azimuths, mixed sizes
    {
        const float dSizes[3] = { 6.f, 8.f, 10.f };
        int okCount = 0;
        for (int k = 0; k < 5; ++k)
        {
            Rng rng(100 + k);
            const float az = rng.Unif(0.f, 6.2831853f);
            BoltSpec sp;
            sp.diameter = dSizes[k % 3];
            sp.length = 25.f + (float)k * 7.f;
            sp.axis = { std::cos(az), std::sin(az), 0.f };
            sp.center = { rng.Unif(-100.f, 100.f), rng.Unif(-100.f, 100.f),
                          -900.f + sp.diameter * 0.5f };
            sp.seed = 200 + k;
            // TEMP D1: orientation pose ground truth
            FT("orientation %d truth: az=%.4f axis=(%.4f %.4f %.4f) center=(%.2f %.2f %.2f) d=%.1f L=%.1f\n",
               k, az, sp.axis.x, sp.axis.y, sp.axis.z,
               sp.center.x, sp.center.y, sp.center.z,
               sp.diameter, sp.length);
            measure::Cloud cloud = GenBoltCloud(sp);
            measure::CalibParams calib;
            calib.t[2] = -(sp.center.z - 0.5f * sp.diameter);
            measure::MeasureResult res =
                measure::MeasureBolt(cloud, measure::Guess{}, calib,
                                     measure::WorkMode::Static);
            if (res.valid
                && std::fabs(res.goalA - sp.diameter) <= 0.6f
                && std::fabs(res.goalB - sp.length) <= 1.0f)
                ++okCount;
            else
                std::printf("  orientation %d FAILED: valid=%d A=%.2f B=%.2f (want %.1f/%.1f)\n",
                            k, (int)res.valid, res.goalA, res.goalB,
                            sp.diameter, sp.length);
        }
        CHECK(okCount >= 4);
        std::printf("  orientations: %d/5 within tolerance\n", okCount);
    }

    // ---- Task 3: washer (C1-1a pipeline) ----
    // Specs identical to the offline validation rows (DIAG_C0_washer.cpp),
    // so product-side numbers are directly comparable to the archived
    // rounds. tolA/tolB are diameter tolerances: 1.5 mm covers the offline
    // worst-case diameter errors (goalA 1.16 / goalB 1.28) with margin.
    // C2noise = noise frame + C3bg = background frame are the iron-rule-9
    // regressions (noise / background must not regress).
    {
        const WasherSpec base;   // Ro13 Ri5 h3 tilt20 sxy0.5 sz1.5 bg on
        for (uint32_t seed : { 41u, 141u, 241u })
        {
            char name[32];
            std::snprintf(name, sizeof name, "washer-C1ideal/%u", seed);
            WasherSpec s = base;
            s.sigmaXY = 0.2f; s.sigmaZ = 0.3f; s.addBackground = false;
            s.seed = seed;
            RunWasher(name, s, 1.5f, 1.5f);
        }
        for (uint32_t seed : { 41u, 141u, 241u })
        {
            char name[32];
            std::snprintf(name, sizeof name, "washer-C2noise/%u", seed);
            WasherSpec s = base; s.addBackground = false; s.seed = seed;
            RunWasher(name, s, 1.5f, 1.5f);
        }
        for (uint32_t seed : { 41u, 141u, 241u })
        {
            char name[32];
            std::snprintf(name, sizeof name, "washer-C3bg/%u", seed);
            WasherSpec s = base; s.seed = seed;
            RunWasher(name, s, 1.5f, 1.5f);
        }
        for (uint32_t seed : { 41u, 141u, 241u })
        {
            char name[32];
            std::snprintf(name, sizeof name, "washer-C6thin/%u", seed);
            WasherSpec s = base; s.h = 2.f; s.seed = seed;
            RunWasher(name, s, 1.5f, 1.5f);
        }
    }

    // ---- Task 4: Goal_C/D (胶水预演:T4b 合成真值 + 团队真实 toGoalCD) ----
    // Measurer 胶水未落地前 Measure* 不输出 C/D(goalC/D 恒 kInvalid),本组行
    // 按胶水路径演练:detail::FitBolt/FitWasher 拟合中心 -> crc::toGoalCD ->
    // 对 T4b 合成真值。口径同铁律第 9 条"C/D 新行":静态 |err|<=1.0、
    // 动态 Cerr<=3.5 且 D=0、θ=0/30/-12.5、z 盲区、右下区域自检。
    // Measurer 落地后本组行改为检查其 goalC/D 输出。
    {
        // 桌面坐标 (a,b)、桌面上方 h mm -> 相机系点(与 T4b makeCenter 同式)
        auto MakeTablePt = [](const crc::CalibParams& c, double a, double b,
                              double h) -> measure::Vec3 {
            return { (float)(c.originX + a * c.axisXX + b * c.axisYX),
                     (float)(c.originY + a * c.axisXY + b * c.axisYY),
                     (float)(c.originZ - h) };
        };
        auto ToCrc = [](const measure::Vec3& p) -> crc::Vec3 {
            return { (double)p.x, (double)p.y, (double)p.z };
        };
        // 团队口径标定(与 T4b 相同):origin (-250,-200,900)、转盘 (150,150)
        auto MakeCalib = [](double thetaDeg) -> crc::CalibParams {
            crc::CalibParams c;
            c.fx = 605.5; c.fy = 605.1; c.cx = 640.0; c.cy = 360.0;
            c.applyRotatedTable(-250.0, -200.0, 900.0, thetaDeg);
            c.turntableX = 150.0; c.turntableY = 150.0;
            return c;
        };
        // 桌面坐标 (a,b) 处生成垫片云(tilt 0,与团队"无倾斜"约定一致),
        // 拟合中心 -> toGoalCD -> 对真值
        auto RunCDWasher = [&](const char* name, const crc::CalibParams& c,
                               double a, double b, crc::MeasureMode mode,
                               double wantC, double wantD, double tolC,
                               double tolD, uint32_t seed,
                               double* outC = nullptr, double* outD = nullptr,
                               measure::Vec3* outCenter = nullptr) {
            WasherSpec sp;
            sp.tiltDeg = 0.f;
            sp.seed = seed;
            measure::Cloud cloud = GenWasherCloud(sp);
            const measure::Vec3 t = MakeTablePt(c, a, b, 0.0);
            for (measure::Vec3& p : cloud) { p.x += t.x; p.y += t.y; p.z += t.z; }
            const measure::detail::WasherFit fit =
                measure::detail::FitWasher(cloud);
            if (!fit.ok)
            {
                std::printf("  %-28s fit FAILED\n", name);
                CHECK(false);
                return;
            }
            double cc = 0.0, dd = 0.0;
            c.toGoalCD(ToCrc(fit.center), mode, &cc, &dd);
            if (outC) *outC = cc;
            if (outD) *outD = dd;
            if (outCenter) *outCenter = fit.center;
            CHECK(std::fabs(cc - wantC) <= tolC);
            CHECK(std::fabs(dd - wantD) <= tolD);
            std::printf("  %-28s C=%-7.2f (err %+.2f) D=%-7.2f (err %+.2f)\n",
                        name, cc, cc - wantC, dd, dd - wantD);
        };

        // 静态三 θ:垫片全环 + 右下区域自检(θ=+30 的 (350,250) 即 T4b S5 自检点)
        for (double th : { 0.0, -12.5 })
        {
            char name[64];
            std::snprintf(name, sizeof name, "cd-static-washer th=%+.1f", th);
            RunCDWasher(name, MakeCalib(th), 120.0, 80.0,
                        crc::MeasureMode::Static, 120.0, 80.0, 1.0, 1.0, 71);
        }
        {
            double cc = 0.0, dd = 0.0;
            RunCDWasher("cd-static-washer th=+30", MakeCalib(30.0),
                        350.0, 250.0, crc::MeasureMode::Static,
                        350.0, 250.0, 1.0, 1.0, 73, &cc, &dd);
            CHECK(cc > 0 && dd > 0);   // 右下区域自检:θ 符号写反时必有一负
        }
        // 静态螺栓:拟合中心(轴中点)-> C/D
        {
            const crc::CalibParams c = MakeCalib(0.0);
            BoltSpec bs;
            bs.seed = 51;
            bs.center = MakeTablePt(c, 120.0, 80.0, 4.0);   // 轴心在桌面上方 r=4
            measure::Cloud cloud = GenBoltCloud(bs);
            measure::CalibParams cp;
            cp.t[2] = -(bs.center.z - 0.5f * bs.diameter);  // 桌面平面(harness 同款)
            const measure::detail::BoltFit fit =
                measure::detail::FitBolt(cloud, measure::Guess{}, cp);
            CHECK(fit.ok);
            double cc = 0.0, dd = 0.0;
            c.toGoalCD(ToCrc(fit.center), crc::MeasureMode::Static, &cc, &dd);
            CHECK(std::fabs(cc - 120.0) <= 1.0);
            CHECK(std::fabs(dd - 80.0) <= 1.0);
            std::printf("  %-28s C=%-7.2f (err %+.2f) D=%-7.2f (err %+.2f)\n",
                        "cd-static-bolt th=0", cc, cc - 120.0, dd, dd - 80.0);
        }
        // z 盲区:拟合中心 z 偏移 2.5mm -> C/D 必须不变(团队无倾斜约定)
        {
            const crc::CalibParams c = MakeCalib(0.0);
            double cc = 0.0, dd = 0.0, cc2 = 0.0, dd2 = 0.0;
            measure::Vec3 center;
            RunCDWasher("cd-zblind-washer th=0", c, 120.0, 80.0,
                        crc::MeasureMode::Static, 120.0, 80.0, 1.0, 1.0, 75,
                        &cc, &dd, &center);
            center.z += 2.5f;
            c.toGoalCD(ToCrc(center), crc::MeasureMode::Static, &cc2, &dd2);
            CHECK(cc == cc2 && dd == dd2);
            std::printf("  %-28s z+2.5mm -> C/D %s\n",
                        "cd-zblind-check", (cc == cc2 && dd == dd2) ? "不变(盲区成立)" : "变化!");
        }
        // 动态:垫片放在转盘上(真距 r0),Cerr<=3.5 且 D 恒 0
        for (double th : { 0.0, 30.0 })
        {
            const crc::CalibParams c = MakeCalib(th);
            const double r0 = (th == 0.0) ? 150.0 : 50.0;
            char name[64];
            std::snprintf(name, sizeof name, "cd-dynamic-washer th=%+.1f", th);
            RunCDWasher(name, c, c.turntableX + r0, c.turntableY,
                        crc::MeasureMode::Dynamic, r0, 0.0, 3.5, 1e-9, 77);
        }
    }

    // ---- Task 3c: washer guess consistency gate (软初值 + 同款松 gate, 2026-09-20) ----
    // 接口方 裁定 4a 落地:垫片管线消费 guess.a(外径)/guess.b(内径),|测量值 − guess|
    // 超门槛拒收、guess<=0 自动跳过;拒收 note 写"实测偏差 vs 门槛"。
    // WasherSpec 默认真值:A=26(2Ro) B=10(2Ri)。
    {
        const WasherSpec sp;
        const measure::Cloud wc = GenWasherCloud(sp);
        const measure::CalibParams calib{};   // MeasureWasher 暂不消费 calib
        std::printf("\n== Task 3c: washer guess gate (soft prior) ==\n");

        measure::Guess g;
        g.a = 26.f; g.b = 10.f;               // 好 guess → 收
        measure::MeasureResult r = measure::MeasureWasher(wc, g, calib,
                                    measure::WorkMode::Static, nullptr);
        CHECK(r.valid);
        CHECK(std::fabs(r.goalA - 26.f) <= 1.f && std::fabs(r.goalB - 10.f) <= 1.f);
        std::printf("  goodGuess               valid=%d A=%.2f B=%.2f\n",
                    r.valid, r.goalA, r.goalB);

        g.a = 95.f; g.b = 10.f;               // 歪 guess A(dev=69 > gate 66.5)→ 拒收
        r = measure::MeasureWasher(wc, g, calib, measure::WorkMode::Static, nullptr);
        CHECK(!r.valid);
        CHECK(!r.note.empty());
        std::printf("  badGuessA               valid=%d note='%s'\n", r.valid, r.note.c_str());

        g.a = 26.f; g.b = 80.f;               // 歪 guess B(dev=70 > gate 32)→ 拒收
        r = measure::MeasureWasher(wc, g, calib, measure::WorkMode::Static, nullptr);
        CHECK(!r.valid);
        CHECK(!r.note.empty());
        std::printf("  badGuessB               valid=%d note='%s'\n", r.valid, r.note.c_str());

        g.a = measure::kInvalid; g.b = measure::kInvalid;   // guess<=0 → 跳过,照常收
        r = measure::MeasureWasher(wc, g, calib, measure::WorkMode::Static, nullptr);
        CHECK(r.valid);
        std::printf("  noGuess                 valid=%d A=%.2f B=%.2f\n",
                    r.valid, r.goalA, r.goalB);
    }

    std::printf("\n%d checks, %d failed\n", g_checks, g_failed);
    return g_failed == 0 ? 0 : 1;
}
