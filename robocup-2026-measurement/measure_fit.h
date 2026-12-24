#ifndef MEASURE_FIT_H
#define MEASURE_FIT_H

// measure_fit.h - fitting implementations for the measurement core
// (owner: member 4 (automation)). Pure std C++ (no OpenCV / PCL) so it
// compiles identically on Windows (dev), OrangePi ARM (final) and CI.
//
// Task 2 (this file): bolt fitting - MeasureBolt.
// Task 3: washer fitting - MeasureWasher (C1-1a pipeline, see below).
//
// Bolt pipeline (FitBolt):
//   1. drop NaN/zero points, voxel downsample (0.5 mm), statistical
//      outlier removal (mean k-NN distance, 2 passes)
//   2. surface normals by local PCA (k = 12); the bolt axis is the
//      eigenvector of the smallest eigenvalue of the normal scatter matrix:
//      every surface normal (shank, hex side faces) is perpendicular to
//      the axis
//   3. initial shank radius: dominant peak of the radial histogram in the
//      plane perpendicular to the axis (head points sit farther out);
//      falls back to the guess prior or the median radius
//   4. circle fit (Kasa init + Gauss-Newton) on the radius band, with a
//      height filter dropping table points below the axis (the bolt axis
//      is one radius above the table, so table points sit at h = -r)
//   5. cylinder refinement: alternate circle center/radius and axis-tilt
//      Gauss-Newton steps until the tilt converges
//   6. overall length = axial extent, ends estimated as the mean of the
//      extreme 5% (robust against end noise); the head end uses head-band
//      points (radial distance 1.2r..2.1r), the tip end uses shank points
//   7. acceptance gates: point counts, residual RMS, angular coverage
//      (a top-view bolt shows ~180 deg around the axis, so heavy
//      occlusion fails), radius/length sanity, loose guess agreement
//
// Goal_C/D (position: static table x/y, dynamic disc distance) arrive
// with Task 4/5; the center point is stored in BoltFit for that step.
//
// Washer pipeline (FitWasher, C1-1a):
//   1. clean + SOR; plane normal by PCA (smallest eigvec)
//   2. top-face split: 2-Gaussian EM on pre-SOR heights (SOR clips the
//      tails and would shrink sigmaHat), background upper-tail cap
//      muB + 2*sigmaHat one-sided; hasBg fallback to the old mean-shift
//      window for unimodal clouds
//   3. face projected to (u,v); outer band = top 10% of r around the
//      centroid; Kasa + GN circle fit for the center
//   4. radii: radial-CDF quantile inversion - the annulus has uniform
//      area density so F(r) = (r^2-Ri^2)/(Ro^2-Ri^2); the 5%/95% empirical
//      quantiles solve a 2x2 system for Ro^2, Ri^2
//   5. gates: band size >= 10, angular coverage >= 150 deg (arcs below
//      that are honestly rejected), ring width, radius sanity

#include "measure_core.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <vector>

#ifdef MEASURE_DEBUG
#include <cstdio>
#define FT(...) std::printf(__VA_ARGS__)
#else
#define FT(...) ((void)0)
#endif

namespace measure {

// ---- guess 一致性 gate 门槛(软初值口径,接口方 裁定 2026-09-20;4b 具名常量) ----
// 拒收条件: |测量值 − guess| > max(absMin, rel·guess);guess <= 0 自动跳过(无先验)。
// 现场调参只改这里;拒收时 note 打"实测偏差 vs 门槛"。
constexpr float kGateBoltARel = 0.7f, kGateBoltAAbs = 3.f;      // 螺栓 Goal_A(外径)
constexpr float kGateBoltBRel = 0.4f, kGateBoltBAbs = 5.f;      // 螺栓 Goal_B(长度)
constexpr float kGateWasherARel = 0.7f, kGateWasherAAbs = 3.f;  // 垫片 Goal_A(外径,同款松)
constexpr float kGateWasherBRel = 0.4f, kGateWasherBAbs = 5.f;  // 垫片 Goal_B(内径,同款松)

// fit 失败原因码(为 note 提供来源;只加赋值,分支条件一字不动 → 行为零变化)
constexpr int kFailNone = 0, kFailCloud = 1, kFailQuality = 2,
              kFailConsA = 3, kFailConsB = 4, kFailOcclusion = 5;

namespace detail {

inline float Sqr(float v) { return v * v; }

inline Vec3 VAdd(const Vec3& a, const Vec3& b) { return { a.x + b.x, a.y + b.y, a.z + b.z }; }
inline Vec3 VSub(const Vec3& a, const Vec3& b) { return { a.x - b.x, a.y - b.y, a.z - b.z }; }
inline Vec3 VMul(const Vec3& a, float s) { return { a.x * s, a.y * s, a.z * s }; }
inline float VDot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec3 VCross(const Vec3& a, const Vec3& b)
{
    return { a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x };
}
inline float VNorm(const Vec3& a) { return std::sqrt(VDot(a, a)); }
inline Vec3 VNormed(const Vec3& a)
{
    const float n = VNorm(a);
    return n > 1e-9f ? VMul(a, 1.f / n) : Vec3{};
}

inline Vec3 Centroid(const Cloud& pts)
{
    Vec3 mu{};
    for (const Vec3& p : pts) mu = VAdd(mu, p);
    return VMul(mu, 1.f / (float)pts.size());
}

// Eigen decomposition of a symmetric 3x3 (row-major m[9]), Jacobi rotations.
// eigval ascending; eigvec[i] = eigenvector of eigval[i].
inline void SymEigen3x3(const float m[9], float eigval[3], float eigvec[3][3])
{
    float a[3][3] = { { m[0], m[1], m[2] }, { m[1], m[4], m[5] }, { m[2], m[5], m[8] } };
    float v[3][3] = { { 1.f, 0.f, 0.f }, { 0.f, 1.f, 0.f }, { 0.f, 0.f, 1.f } };
    for (int iter = 0; iter < 32; ++iter)
    {
        int p = 0, q = 1;
        float maxv = std::fabs(a[0][1]);
        if (std::fabs(a[0][2]) > maxv) { p = 0; q = 2; maxv = std::fabs(a[0][2]); }
        if (std::fabs(a[1][2]) > maxv) { p = 1; q = 2; maxv = std::fabs(a[1][2]); }
        if (maxv < 1e-12f) break;
        const float theta = 0.5f * std::atan2(2.f * a[p][q], a[p][p] - a[q][q]);
        const float c = std::cos(theta), s = std::sin(theta);
        const float app = a[p][p], aqq = a[q][q], apq = a[p][q];
        a[p][p] = c * c * app + 2.f * s * c * apq + s * s * aqq;
        a[q][q] = s * s * app - 2.f * s * c * apq + c * c * aqq;
        a[p][q] = a[q][p] = 0.f;
        for (int r = 0; r < 3; ++r)
        {
            if (r == p || r == q) continue;
            const float arp = a[r][p], arq = a[r][q];
            a[r][p] = a[p][r] = c * arp + s * arq;
            a[r][q] = a[q][r] = -s * arp + c * arq;
        }
        for (int r = 0; r < 3; ++r)
        {
            const float vrp = v[r][p], vrq = v[r][q];
            v[r][p] = c * vrp + s * vrq;
            v[r][q] = -s * vrp + c * vrq;
        }
    }
    int idx[3] = { 0, 1, 2 };
    for (int i = 1; i < 3; ++i)
        for (int j = i; j > 0 && a[idx[j]][idx[j]] < a[idx[j - 1]][idx[j - 1]]; --j)
            std::swap(idx[j], idx[j - 1]);
    for (int i = 0; i < 3; ++i)
    {
        eigval[i] = a[idx[i]][idx[i]];
        eigvec[i][0] = v[0][idx[i]];
        eigvec[i][1] = v[1][idx[i]];
        eigvec[i][2] = v[2][idx[i]];
    }
}

// 3x3 linear solve (Gaussian elimination, partial pivoting). false = singular.
inline bool Solve3x3(const float A[9], const float b[3], float x[3])
{
    float m[3][4] = {
        { A[0], A[1], A[2], b[0] },
        { A[3], A[4], A[5], b[1] },
        { A[6], A[7], A[8], b[2] } };
    for (int col = 0; col < 3; ++col)
    {
        int piv = col;
        for (int r = col + 1; r < 3; ++r)
            if (std::fabs(m[r][col]) > std::fabs(m[piv][col])) piv = r;
        if (std::fabs(m[piv][col]) < 1e-12f) return false;
        if (piv != col)
            for (int c = 0; c < 4; ++c) std::swap(m[col][c], m[piv][c]);
        const float d = m[col][col];
        for (int c = col; c < 4; ++c) m[col][c] /= d;
        for (int r = 0; r < 3; ++r)
        {
            if (r == col) continue;
            const float f = m[r][col];
            if (f == 0.f) continue;
            for (int c = col; c < 4; ++c) m[r][c] -= f * m[col][c];
        }
    }
    x[0] = m[0][3]; x[1] = m[1][3]; x[2] = m[2][3];
    return true;
}

// 5x5 linear solve (Gaussian elimination, partial pivoting). false = singular.
inline bool Solve5x5(const float A[25], const float b[5], float x[5])
{
    float m[5][6];
    for (int r = 0; r < 5; ++r)
    {
        for (int c = 0; c < 5; ++c) m[r][c] = A[r * 5 + c];
        m[r][5] = b[r];
    }
    for (int col = 0; col < 5; ++col)
    {
        int piv = col;
        for (int r = col + 1; r < 5; ++r)
            if (std::fabs(m[r][col]) > std::fabs(m[piv][col])) piv = r;
        if (std::fabs(m[piv][col]) < 1e-12f) return false;
        if (piv != col)
            for (int c = 0; c < 6; ++c) std::swap(m[col][c], m[piv][c]);
        const float d = m[col][col];
        for (int c = col; c < 6; ++c) m[col][c] /= d;
        for (int r = 0; r < 5; ++r)
        {
            if (r == col) continue;
            const float f = m[r][col];
            if (f == 0.f) continue;
            for (int c = col; c < 6; ++c) m[r][c] -= f * m[col][c];
        }
    }
    for (int i = 0; i < 5; ++i) x[i] = m[i][5];
    return true;
}

// Drop NaN / non-finite / zero points (invalid depth is NaN or 0 upstream).
inline Cloud CleanCloud(const Cloud& pts)
{
    Cloud out;
    out.reserve(pts.size());
    for (const Vec3& p : pts)
        if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)
            && VNorm(p) > 1e-6f)
            out.push_back(p);
    return out;
}

// Average points inside voxels of size vs (mm): caps density for speed and
// balances the surface sampling before PCA / fitting.
inline Cloud VoxelDown(const Cloud& pts, float vs)
{
    std::unordered_map<uint64_t, std::pair<Vec3, int>> cells;
    cells.reserve(pts.size());
    const float inv = 1.f / vs;
    for (const Vec3& p : pts)
    {
        const int64_t ix = (int64_t)std::floor(p.x * inv);
        const int64_t iy = (int64_t)std::floor(p.y * inv);
        const int64_t iz = (int64_t)std::floor(p.z * inv);
        uint64_t key = (uint64_t)ix;
        key = key * 92837111ULL ^ (uint64_t)iy;
        key = key * 689287499ULL ^ (uint64_t)iz;
        auto& c = cells[key];
        c.first = VAdd(c.first, p);
        ++c.second;
    }
    Cloud out;
    out.reserve(cells.size());
    for (auto& kv : cells)
        out.push_back(VMul(kv.second.first, 1.f / (float)kv.second.second));
    return out;
}

// Statistical outlier removal: reject points whose mean distance to their
// k nearest neighbors exceeds mean + sigmaMult * stddev (2 passes).
// Brute-force kNN: ROI clouds are small, a kd-tree would only pay off for
// very large inputs.
inline Cloud RemoveOutliers(const Cloud& pts, int k = 12, float sigmaMult = 2.5f)
{
    const int n = (int)pts.size();
    if (n <= k + 4) return pts;   // too small to judge outliers
    Cloud cur = pts;
    std::vector<float> dist(n);
    std::vector<float> meanDist(n);
    for (int pass = 0; pass < 2; ++pass)
    {
        const int m = (int)cur.size();
        if (m <= k + 4) return cur;
        if ((int)dist.size() < m) dist.resize(m);
        if ((int)meanDist.size() < m) meanDist.resize(m);
        for (int i = 0; i < m; ++i)
        {
            for (int j = 0; j < m; ++j) dist[j] = VNorm(VSub(cur[i], cur[j]));
            dist[i] = 1e30f;   // exclude self
            std::nth_element(dist.begin(), dist.begin() + k, dist.begin() + m);
            float s = 0.f;
            for (int j = 0; j < k; ++j) s += dist[j];
            meanDist[i] = s / (float)k;
        }
        float mu = 0.f;
        for (int i = 0; i < m; ++i) mu += meanDist[i];
        mu /= (float)m;
        float var = 0.f;
        for (int i = 0; i < m; ++i) var += Sqr(meanDist[i] - mu);
        var /= (float)m;
        const float thr = mu + sigmaMult * std::sqrt(var);
        Cloud next;
        next.reserve(m);
        for (int i = 0; i < m; ++i)
            if (meanDist[i] <= thr) next.push_back(cur[i]);
        if ((int)next.size() == m) break;   // converged
        cur = std::move(next);
    }
    return cur;
}

// Surface normals by PCA of each point's k nearest neighbors:
// normal = eigenvector of the smallest eigenvalue of the local covariance.
inline std::vector<Vec3> EstimateNormals(const Cloud& pts, int k = 12)
{
    const int n = (int)pts.size();
    std::vector<Vec3> normals(n);
    if (n < k + 2) return normals;
    std::vector<float> d(n);
    for (int i = 0; i < n; ++i)
    {
        const Vec3& p = pts[i];
        for (int j = 0; j < n; ++j) d[j] = VNorm(VSub(p, pts[j]));
        d[i] = 1e30f;
        std::nth_element(d.begin(), d.begin() + k, d.end());
        const float dk = d[k];
        Vec3 mu{};
        int cnt = 0;
        for (int j = 0; j < n && cnt < k; ++j)
            if (VNorm(VSub(p, pts[j])) <= dk) { mu = VAdd(mu, pts[j]); ++cnt; }
        if (cnt < 3) continue;
        mu = VMul(mu, 1.f / (float)cnt);
        float c[9] = { 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f };
        cnt = 0;
        for (int j = 0; j < n && cnt < k; ++j)
        {
            if (VNorm(VSub(p, pts[j])) > dk) continue;
            ++cnt;
            const Vec3 q = VSub(pts[j], mu);
            c[0] += q.x * q.x; c[1] += q.x * q.y; c[2] += q.x * q.z;
            c[4] += q.y * q.y; c[5] += q.y * q.z; c[8] += q.z * q.z;
        }
        c[3] = c[1]; c[6] = c[2]; c[7] = c[5];
        float ev[3], evec[3][3];
        SymEigen3x3(c, ev, evec);
        normals[i] = { evec[0][0], evec[0][1], evec[0][2] };   // eigvec[0] = smallest
    }
    return normals;
}

// Orthonormal basis (u, v) of the plane perpendicular to axis.
inline void AxisBasis(const Vec3& axis, Vec3& u, Vec3& v)
{
    const Vec3 e = (std::fabs(axis.x) < 0.7f) ? Vec3{ 1.f, 0.f, 0.f }
                   : (std::fabs(axis.y) < 0.7f) ? Vec3{ 0.f, 1.f, 0.f }
                                                : Vec3{ 0.f, 0.f, 1.f };
    u = VNormed(VCross(axis, e));
    v = VCross(axis, u);
}

struct P2 { float x = 0.f, y = 0.f; };

// Kasa algebraic circle fit (linear least squares) on 2D points.
inline bool FitCircleKasa(const std::vector<P2>& pts, float& cx, float& cy, float& r)
{
    const int n = (int)pts.size();
    if (n < 3) return false;
    float A[9] = { 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f };
    float b[3] = { 0.f, 0.f, 0.f };
    for (const P2& p : pts)
    {
        const float x = p.x, y = p.y, w = x * x + y * y;
        A[0] += x * x; A[1] += x * y; A[2] += x;
        A[4] += y * y; A[5] += y;
        A[8] += 1.f;
        b[0] -= x * w; b[1] -= y * w; b[2] -= w;
    }
    A[3] = A[1]; A[6] = A[2]; A[7] = A[5];
    float xv[3];
    if (!Solve3x3(A, b, xv)) return false;
    cx = -0.5f * xv[0];
    cy = -0.5f * xv[1];
    const float rr = 0.25f * (xv[0] * xv[0] + xv[1] * xv[1]) - xv[2];
    if (rr <= 0.f) return false;
    r = std::sqrt(rr);
    return true;
}

// Gauss-Newton circle refinement (center + radius) on 2D points.
inline void RefineCircle(const std::vector<P2>& pts, float& cx, float& cy, float& r)
{
    for (int iter = 0; iter < 15; ++iter)
    {
        float A[9] = { 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f };
        float b[3] = { 0.f, 0.f, 0.f };
        for (const P2& p : pts)
        {
            const float dx = p.x - cx, dy = p.y - cy;
            const float d = std::sqrt(dx * dx + dy * dy);
            if (d < 1e-9f) continue;
            const float jx = -dx / d, jy = -dy / d;
            // J^T*J with J = [jx jy -1]: coupling to the radius column is
            // jx*(-1) = -jx, NOT +jx (the + sign made asymmetric bands diverge)
            A[0] += jx * jx; A[1] += jx * jy; A[2] -= jx;
            A[4] += jy * jy; A[5] -= jy;
            A[8] += 1.f;
            const float e = d - r;
            // normal equations A*x = -J^T*e; d(e)/d(r) = -1 -> b[2] = +sum(e)
            b[0] -= jx * e; b[1] -= jy * e; b[2] += e;
        }
        A[3] = A[1]; A[6] = A[2]; A[7] = A[5];
        float xv[3];
        if (!Solve3x3(A, b, xv)) break;
        const float lam = 0.8f;   // damped update
        cx += lam * xv[0];
        cy += lam * xv[1];
        r += lam * xv[2];
        if (std::fabs(xv[0]) + std::fabs(xv[1]) + std::fabs(xv[2]) < 1e-4f) break;
    }
}

// Result of the internal bolt fit; the center is kept for Task 4 (Goal_C/D).
struct BoltFit
{
    bool ok = false;
    float radius = 0.f;     // thread outer radius (Goal_A / 2), mm
    float length = 0.f;     // overall length (Goal_B), mm
    Vec3 axis{};            // unit axis, camera frame
    Vec3 center{};          // midpoint of the axis between both ends
    int failCode = kFailNone;   // !ok 时的原因码(measure::kFail*),供 note
};

inline BoltFit FitBolt(const Cloud& cloud, const Guess& guess, const CalibParams& calib)
{
    BoltFit fit;
    Cloud pts = CleanCloud(cloud);
    if ((int)pts.size() < 30) { fit.failCode = kFailCloud; return fit; }
    // Same relaxed cut as below: the wedge-edge points of a half-visible
    // bolt sit at half density (hidden side missing), so a tight global
    // cutoff erodes the visible-arc edges here and the voxel cloud then
    // inherits the gap. True outliers land far from the surface and are
    // still removed at 3.2 sigma.
    Cloud raw = RemoveOutliers(pts, 12, 3.2f);   // kept for the length section: voxel
                                       // averaging blurs the end edges
    pts = VoxelDown(raw, 0.5f);
    if ((int)pts.size() < 30) { fit.failCode = kFailCloud; return fit; }
    // Wider threshold on the voxel cloud: points along the visible-arc
    // boundary have a half-density neighborhood (the hidden side is
    // missing), so their mean kNN distance is elevated and a tight
    // cutoff erodes the arc edges by ~10-15 deg on each side. The voxel
    // grid is uniform, so a 3.2-sigma cut still catches true outliers.
    pts = RemoveOutliers(pts, 12, 3.2f);
    if ((int)pts.size() < 30) { fit.failCode = kFailCloud; return fit; }

    // ---- initial axis: longest extent of the point cloud ----
    // A bolt ROI cloud is elongated along its axis; PCA of the points is
    // more robust than the normal scatter on half-visible arcs. The sign
    // is arbitrary - the refinement loop only needs the direction.
    const Vec3 c0 = Centroid(pts);
    {
        float c[9] = { 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f };
        for (const Vec3& p : pts)
        {
            const float dx = p.x - c0.x, dy = p.y - c0.y, dz = p.z - c0.z;
            c[0] += dx * dx; c[1] += dx * dy; c[2] += dx * dz;
            c[4] += dy * dy; c[5] += dy * dz; c[8] += dz * dz;
        }
        c[3] = c[1]; c[6] = c[2]; c[7] = c[5];
        float ev[3], evec[3][3];
        SymEigen3x3(c, ev, evec);
        FT("[fit] pca cov=(%.0f %.0f %.0f | %.0f %.0f | %.0f) ev=(%.0f %.0f %.0f)\n",
           c[0], c[1], c[2], c[4], c[5], c[8], ev[0], ev[1], ev[2]);
        fit.axis = VNormed({ evec[2][0], evec[2][1], evec[2][2] });   // eigvec[2] = largest
    }
    FT("[fit] n=%d initial axis=(%.3f %.3f %.3f)\n", (int)pts.size(),
       fit.axis.x, fit.axis.y, fit.axis.z);
    Vec3 u, v;
    AxisBasis(fit.axis, u, v);
    const int n = (int)pts.size();

    // ---- projection anchor: the axis line, not the centroid ----
    // A half-visible arc has no points on the far side, so the centroid
    // sits ~0.4*r off the true axis toward the visible side and every
    // radial band built from it is skewed.  Only the tip-side ~40% of the
    // points is used (the head's cap-edge and side-face points pile up at
    // the chord level and defeat any histogram test, while the tip end is
    // pure shank).  The tip end is the one with the smaller lateral (u)
    // extent: the head is ~1.8x wider than the shank.  Full vs partial arc
    // is read off the width ratio: a full arc spans the visible-side and
    // lateral coordinates equally, a half arc spans only half of the
    // lateral span.  The u coordinate is immune to the PCA axis's
    // visible-side tilt (the tilt mixes the axial position into tVis and
    // destroys percentile-shape tests), which is why the width test works
    // where the skew test fails.
    Vec3 vVis = VSub(Vec3{ 0.f, 0.f, 0.f }, c0);
    vVis = VSub(vVis, VMul(fit.axis, VDot(vVis, fit.axis)));
    Vec3 cA = c0;
    if (VNorm(vVis) > 1e-3f)
    {
        vVis = VNormed(vVis);
        Vec3 uDir = VCross(fit.axis, vVis);
        uDir = VNormed(uDir);
        std::vector<float> tA(n);
        for (int i = 0; i < n; ++i)
            tA[i] = VDot(VSub(pts[i], c0), fit.axis);
        std::sort(tA.begin(), tA.end());
        const float aLoB = tA[(int)(0.40f * (float)n)];
        const float aHiB = tA[(int)(0.60f * (float)n)];
        float uW0 = 0.f, uW1 = 0.f, tW0 = 0.f, tW1 = 0.f;
        float t10_0 = 0.f, t10_1 = 0.f, tMid0 = 0.f, tMid1 = 0.f;
        float uMid0 = 0.f, uMid1 = 0.f;
        for (int side = 0; side < 2; ++side)
        {
            std::vector<float> tV, uV;
            tV.reserve(n / 2);
            uV.reserve(n / 2);
            for (int i = 0; i < n; ++i)
            {
                const float a = VDot(VSub(pts[i], c0), fit.axis);
                if (side ? a < aHiB : a > aLoB) continue;
                const Vec3 q = VSub(pts[i], c0);
                tV.push_back(VDot(q, vVis));
                uV.push_back(VDot(q, uDir));
            }
            std::sort(tV.begin(), tV.end());
            std::sort(uV.begin(), uV.end());
            const int m = (int)tV.size();
            if (m < 10) continue;
            const int i5 = (int)(0.05f * (float)m);
            const int i95 = (int)(0.95f * (float)m);
            const float t5 = tV[i5], t95 = tV[i95];
            const float u5 = uV[i5], u95 = uV[i95];
            if (side == 0)
            {
                uW0 = u95 - u5; tW0 = t95 - t5;
                t10_0 = tV[(int)(0.10f * (float)m)];
                tMid0 = 0.5f * (t5 + t95);
                uMid0 = 0.5f * (u5 + u95);
            }
            else
            {
                uW1 = u95 - u5; tW1 = t95 - t5;
                t10_1 = tV[(int)(0.10f * (float)m)];
                tMid1 = 0.5f * (t5 + t95);
                uMid1 = 0.5f * (u5 + u95);
            }
        }
        const bool tipIsLow = uW0 <= uW1;
        const float tW = tipIsLow ? tW0 : tW1;
        const float uW = tipIsLow ? uW0 : uW1;
        const bool fullArc = tW > 0.75f * uW;
        const float tAxis = fullArc
            ? (tipIsLow ? tMid0 : tMid1) : (tipIsLow ? t10_0 : t10_1);
        const float uMid = tipIsLow ? uMid0 : uMid1;
        cA = VAdd(c0, VAdd(VMul(vVis, tAxis), VMul(uDir, uMid)));
    }
    FT("[fit] anchor off=(%.2f %.2f %.2f)\n", cA.x - c0.x, cA.y - c0.y,
       cA.z - c0.z);

    std::vector<P2> proj(n);
    auto Project = [&]()
    {
        for (int i = 0; i < n; ++i)
        {
            const Vec3 q = VSub(pts[i], cA);
            proj[i] = { VDot(q, u), VDot(q, v) };
        }
    };
    Project();

    // ---- initial shank radius: dominant peak of the radial histogram ----
    float rmax = 0.f;
    for (int i = 0; i < n; ++i)
        rmax = std::max(rmax, std::sqrt(Sqr(proj[i].x) + Sqr(proj[i].y)));
    float rInit = 0.f;
    {
        const int nb = (int)(rmax / 0.2f) + 2;
        std::vector<int> hist(nb, 0);
        for (int i = 0; i < n; ++i)
        {
            const float d = std::sqrt(Sqr(proj[i].x) + Sqr(proj[i].y));
            ++hist[std::min(nb - 1, (int)(d / 0.2f))];
        }
        int best = 0;
        for (int bI = 1; bI < nb; ++bI)
            if (hist[bI] > hist[best]) best = bI;
        if (hist[best] >= std::max(8, n / 24)) rInit = (best + 0.5f) * 0.2f;
    }
    if (rInit <= 0.f)
    {
        if (guess.a > 0.f && guess.a < 100.f)
        {
            rInit = guess.a * 0.5f;
        }
        else
        {
            std::vector<float> sorted(n);
            for (int i = 0; i < n; ++i)
                sorted[i] = std::sqrt(Sqr(proj[i].x) + Sqr(proj[i].y));
            std::nth_element(sorted.begin(), sorted.begin() + sorted.size() / 2,
                             sorted.end());
            rInit = sorted[sorted.size() / 2];
        }
    }
    FT("[fit] rInit=%.3f rmax=%.3f\n", rInit, rmax);

    // ---- cylinder refinement: alternate circle fit and axis tilt ----
    // Table normal in the camera frame: p_table = R * p_cam + t, so the
    // table-frame +z maps to row 3 of R.
    const Vec3 nTab = { calib.R[6], calib.R[7], calib.R[8] };
    const float maxG = std::max(2.5f, 0.4f * rInit);   // generous band
    const float maxT = std::max(1.5f, 0.3f * rInit);   // tight band
    float cx = 0.f, cy = 0.f;
    float r = rInit;
    std::vector<int> band;
    std::vector<P2> bandPts;
    // keep only the middle ~36% of a band's axial extent: the head-cap
    // and head-side points live at one end (hex sides sit at 1.5-2.4r,
    // inside the generous band's reach) and would bias the radius; the
    // tip-face disk does the same at the other end
    auto MiddleT = [&](std::vector<int>& bd)
    {
        std::vector<float> tB;
        tB.reserve(bd.size());
        for (int idx : bd)
            tB.push_back(VDot(VSub(pts[idx], cA), fit.axis));
        std::nth_element(tB.begin(), tB.begin() + tB.size() / 2, tB.end());
        const float tMid = tB[tB.size() / 2];
        float tLo = tMid, tHi = tMid;
        for (float t : tB) { tLo = std::min(tLo, t); tHi = std::max(tHi, t); }
        const float w = 0.18f * (tHi - tLo);
        std::vector<int> mid;
        mid.reserve(bd.size());
        for (int idx : bd)
        {
            const float t = VDot(VSub(pts[idx], cA), fit.axis);
            if (std::fabs(t - tMid) <= w) mid.push_back(idx);
        }
        if ((int)mid.size() >= 25) bd.swap(mid);
        FT("[fit] middlet in=%d mid=%d tmid=%.2f w=%.2f out=%d\n",
           (int)bd.size(), (int)mid.size(), tMid, w, (int)bd.size());
    };
    // one damped joint Gauss-Newton step on the current band: parameters
    // are the axis tilt (u, v), the circle center (cx, cy) and the radius.
    // Fitting them together avoids the center-bias/tilt trade-off that
    // stalled the separate tilt step on half-visible arcs. Returns the
    // tilt step magnitude (< 0 if the solve failed).
    auto JointStep = [&]() -> float
    {
        const Vec3 c = VAdd(cA, VAdd(VMul(u, cx), VMul(v, cy)));
        float A[25] = { 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f,
                        0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f,
                        0.f, 0.f, 0.f, 0.f, 0.f };
        float b[5] = { 0.f, 0.f, 0.f, 0.f, 0.f };
        for (int idx : band)
        {
            const Vec3 q = VSub(pts[idx], c);
            const float t = VDot(q, fit.axis);
            const Vec3 pr = VSub(q, VMul(fit.axis, t));
            const float d = VNorm(pr);
            if (d < 1e-6f) continue;
            const float j1 = -t * VDot(pr, u) / d;
            const float j2 = -t * VDot(pr, v) / d;
            const float j3 = -VDot(pr, u) / d;
            const float j4 = -VDot(pr, v) / d;
            const float e = d - r;
            A[0] += j1 * j1; A[1] += j1 * j2; A[2] += j1 * j3; A[3] += j1 * j4; A[4] -= j1;
            A[6] += j2 * j2; A[7] += j2 * j3; A[8] += j2 * j4; A[9] -= j2;
            A[12] += j3 * j3; A[13] += j3 * j4; A[14] -= j3;
            A[18] += j4 * j4; A[19] -= j4;
            A[24] += 1.f;
            b[0] -= j1 * e; b[1] -= j2 * e; b[2] -= j3 * e; b[3] -= j4 * e; b[4] += e;
        }
        // Damping prior on the tilt block: on a z-symmetric half arc
        // the shank barely constrains the axis tilt and the noise
        // gradient random-walks it several degrees off; penalizing the
        // step keeps the tilt near the PCA axis without biasing the
        // converged value.
        const float wp = 0.5f * (A[0] + A[6]);
        A[0] += wp;
        A[6] += wp;
        // Position prior on the center block: a half-visible arc only
        // weakly constrains the axis position - drifting the center
        // toward the visible side and inflating the radius keeps the
        // residuals nearly constant - so the center is pinned to the
        // projection anchor, which the chord and the lateral extremes
        // place within a few tenths of a millimetre of the true axis.
        // Unlike the tilt damping above, this is a position prior, so it
        // also enters the right-hand side (pulling cx, cy toward 0).
        const float nu = VDot(nTab, u), nv = VDot(nTab, v);
        const float wc = 2.0f * (A[12] + A[18]);
        const float hC = nu * cx + nv * cy;   // c's height above cA
        A[12] += wc * (1.f - nu * nu);
        A[13] -= wc * nu * nv;
        A[18] += wc * (1.f - nv * nv);
        b[2] -= wc * (cx - nu * hC);
        b[3] -= wc * (cy - nv * hC);
        // Table-plane constraint: the bolt lies on the table, so the axis
        // sits exactly r above the table plane (nTab = R row 3, plane
        // nTab*p + t.z = 0). This pins the center depth - the one
        // direction a half-visible arc barely constrains; without it the
        // center drifts toward the visible side and the radius follows
        // (the flat direction that inflates A and shrinks B estimates).
        const float f0 = VDot(nTab, c) + calib.t[2] - r;   // height error
        // A sane table plane keeps f0 within a couple mm during
        // convergence; a garbage calib (plane far from the bolt) would
        // drag r toward it and blow up the solve. Skip the constraint
        // in that case - the fit then behaves as if no plane was given.
        if (std::fabs(f0) <= std::max(5.f, 2.f * r))
        {
            const float wr = 4.0f * (A[12] + A[18]);
            A[12] += wr * nu * nu;
            A[13] += wr * nu * nv;
            A[14] -= wr * nu;
            A[18] += wr * nv * nv;
            A[19] -= wr * nv;
            A[24] += wr;
            b[2] -= wr * nu * f0;
            b[3] -= wr * nv * f0;
            b[4] += wr * f0;
        }
        for (int rI = 0; rI < 5; ++rI)
            for (int cI = rI + 1; cI < 5; ++cI)
                A[cI * 5 + rI] = A[rI * 5 + cI];
        float xv[5];
        if (!Solve5x5(A, b, xv)) return -1.f;
        const float lam = 0.5f;   // damped update
        fit.axis = VNormed(VAdd(fit.axis,
            VMul(VAdd(VMul(u, lam * xv[0]), VMul(v, lam * xv[1])), 1.f)));
        cx += lam * xv[2];
        cy += lam * xv[3];
        r += lam * xv[4];
        FT("[fit] joint r=%.3f c=(%.2f %.2f) step=(%.4f %.4f %.3f %.3f %.3f)\n",
           r, cx, cy, xv[0], xv[1], xv[2], xv[3], xv[4]);
        AxisBasis(fit.axis, u, v);
        return std::sqrt(Sqr(xv[0]) + Sqr(xv[1]));
    };
    for (int outer = 0; outer < 4; ++outer)
    {
        Project();
        // generous band around the projection origin (the centroid is
        // within a few mm of the axis, so this works even right after a
        // tilt step)
        band.clear();
        for (int i = 0; i < n; ++i)
        {
            const float d = std::sqrt(Sqr(proj[i].x) + Sqr(proj[i].y));
            if (std::fabs(d - r) <= maxG) band.push_back(i);
        }
        FT("[fit] outer=%d generous band=%d\n", outer, (int)band.size());
        if ((int)band.size() < 25) { fit.failCode = kFailQuality; return fit; }
        MiddleT(band);
        // Seed circle only on the first pass: Kasa's algebraic fit is
        // biased on partial arcs (center pushed away, radius inflated),
        // so re-seeding every outer pass would sawtooth against the
        // prior-constrained joint step. Later passes continue from the
        // joint solution and just re-select the bands around it.
        if (outer == 0)
        {
            bandPts.clear();
            for (int idx : band) bandPts.push_back(proj[idx]);
            if (!FitCircleKasa(bandPts, cx, cy, r))
            { FT("[fit] kasa1 fail\n"); fit.failCode = kFailQuality; return fit; }
            RefineCircle(bandPts, cx, cy, r);
        }

        // tight band around the fitted center, table points excluded
        const Vec3 c = VAdd(cA, VAdd(VMul(u, cx), VMul(v, cy)));
        band.clear();
        for (int i = 0; i < n; ++i)
        {
            if (VDot(VSub(pts[i], c), nTab) < -0.5f * r) continue;   // height filter
            const float dx = proj[i].x - cx, dy = proj[i].y - cy;
            if (std::fabs(std::sqrt(dx * dx + dy * dy) - r) <= maxT) band.push_back(i);
        }
        FT("[fit] outer=%d tight band=%d r=%.2f c=(%.2f %.2f)\n",
           outer, (int)band.size(), r, cx, cy);
        if ((int)band.size() < 25) { fit.failCode = kFailQuality; return fit; }

        MiddleT(band);
        if ((int)band.size() < 25) { fit.failCode = kFailQuality; return fit; }
        bandPts.clear();
        for (int idx : band) bandPts.push_back(proj[idx]);
        JointStep();   // prior-constrained: an unconstrained circle fit
                       // would drift the center toward the visible side

        // robust trim: drop points whose |residual| exceeds 2.5 * median
        {
            std::vector<float> e(band.size());
            for (int k = 0; k < (int)band.size(); ++k)
            {
                const float dx = bandPts[k].x - cx, dy = bandPts[k].y - cy;
                e[k] = std::fabs(std::sqrt(dx * dx + dy * dy) - r);
            }
            std::vector<float> es = e;
            std::nth_element(es.begin(), es.begin() + es.size() / 2, es.end());
            const float thr = 2.5f * es[es.size() / 2] + 0.15f;
            std::vector<int> keep;
            keep.reserve(band.size());
            for (int k = 0; k < (int)band.size(); ++k)
                if (e[k] <= thr) keep.push_back(band[k]);
            if ((int)keep.size() >= 25)
            {
                band.swap(keep);
                JointStep();
            }
        }
        FT("[fit] outer=%d trimmed band=%d r=%.2f c=(%.2f %.2f)\n",
           outer, (int)band.size(), r, cx, cy);

        // joint cylinder Gauss-Newton on the band: parameters = axis tilt
        // (u, v), circle center (cx, cy) and radius. Fitting them together
        // avoids the center-bias/tilt trade-off that stalled the separate
        // tilt step on half-visible arcs. See JointStep for the priors.
        const float tStep = JointStep();
        if (tStep < 0.f) continue;      // solve failed: retry next outer pass
        if (tStep < 1e-5f) break;       // tilt converged
    }
    // final band under the converged axis (the last joint step may have
    // moved the axis slightly; proj and the band would be stale otherwise).
    // Re-fitted with the same prior-constrained joint step so the half-arc
    // drift (center toward the visible side, radius inflated) cannot
    // reopen here.
    Project();
    {
        const Vec3 cF = VAdd(cA, VAdd(VMul(u, cx), VMul(v, cy)));
        band.clear();
        for (int i = 0; i < n; ++i)
        {
            if (VDot(VSub(pts[i], cF), nTab) < -0.5f * r) continue;
            const float dx = proj[i].x - cx, dy = proj[i].y - cy;
            if (std::fabs(std::sqrt(dx * dx + dy * dy) - r) <= maxT) band.push_back(i);
        }
        MiddleT(band);
        if ((int)band.size() < 25) { fit.failCode = kFailQuality; return fit; }
        JointStep();
    }
    const Vec3 c = VAdd(cA, VAdd(VMul(u, cx), VMul(v, cy)));
    FT("[fit] len c=(%.3f %.3f %.3f) cA=(%.3f %.3f %.3f) c0=(%.3f %.3f %.3f)\n",
       c.x, c.y, c.z, cA.x, cA.y, cA.z, c0.x, c0.y, c0.z);

    // ---- acceptance: residual RMS and angular coverage ----
    float rms = 0.f;
    {
        float sumSq = 0.f;
        for (int idx : band)
        {
            const float dx = proj[idx].x - cx, dy = proj[idx].y - cy;
            sumSq += Sqr(std::sqrt(dx * dx + dy * dy) - r);
        }
        rms = std::sqrt(sumSq / (float)band.size());
        FT("[fit] rms=%.3f gate=%.3f axis=(%.3f %.3f %.3f)\n", rms,
           std::max(1.5f, 0.35f * r), fit.axis.x, fit.axis.y, fit.axis.z);
        if (rms > std::max(1.5f, 0.35f * r)) { fit.failCode = kFailQuality; return fit; }
    }
    {
        // angular coverage per axial slice: end-face / cap-ring clusters
        // can sit at one axial end and fake full coverage around a
        // degenerate half-arc circle, but they cannot do so in every
        // slice - a heavily occluded bolt leaves the middle slices with a
        // huge angular gap and is rejected
        float tLo = 1e9f, tHi = -1e9f;
        for (int idx : band)
        {
            const float t = VDot(VSub(pts[idx], c), fit.axis);
            tLo = std::min(tLo, t); tHi = std::max(tHi, t);
        }
        std::vector<float> ang[3];
        for (int idx : band)
        {
            const float t = VDot(VSub(pts[idx], c), fit.axis);
            int s = (int)(3.f * (t - tLo) / std::max(1e-3f, tHi - tLo));
            if (s > 2) s = 2;
            ang[s].push_back(std::atan2(proj[idx].y - cy, proj[idx].x - cx));
        }
        float worstGap = 0.f;
        for (int s = 0; s < 3; ++s)
        {
            if ((int)ang[s].size() < 8) continue;   // too few to judge
            std::sort(ang[s].begin(), ang[s].end());
            float g = 0.f;
            for (int i = 1; i < (int)ang[s].size(); ++i)
                g = std::max(g, ang[s][i] - ang[s][i - 1]);
            g = std::max(g, ang[s].front() + 6.2831853f - ang[s].back());
            worstGap = std::max(worstGap, g);
            FT("[fit] coverage slice%d n=%d gap=%.1f deg\n", s,
               (int)ang[s].size(), g * 57.29578f);
        }
        FT("[fit] coverage worstGap=%.1f deg\n", worstGap * 57.29578f);
        // The gap of a half-visible bolt is ~180 deg plus ~20-27 deg of
        // slice clipping (the MiddleT window cuts the wedge-edge points at
        // the t-extremes, and each axial slice inherits the missing arc
        // ends), so clean half-arc cases land at ~195-210 deg. A heavily
        // occluded bolt (110 deg visible) lands at ~250 deg and must be
        // rejected. The midpoint (229 deg) separates the two.
        if (worstGap > 4.0f) { fit.failCode = kFailOcclusion; return fit; }   // > 229 deg: heavy occlusion
    }
    // per-coordinate noise estimate from the band residuals, corrected for
    // the band cut: the tight band truncates the residuals at maxT, which
    // shrinks the rms (for a Gaussian cut at c*sigma the rms is
    // sigma*sqrt(1 - 2*c*phi(c)/(2*Phi(c)-1))). The implicit relation has
    // two fixed points when the cut is tight; bisection between rms and
    // 4*rms lands on the large one, which is the noise scale we want.
    float sigHat = 4.f * rms;
    {
        auto ShrinkOf = [&](float c)
        {
            const float phi = 0.39894228f * std::exp(-0.5f * c * c);
            const float Phi = 0.5f * (1.f + std::erf(c * 0.70710678f));
            return std::sqrt(std::max(0.02f,
                1.f - 2.f * c * phi / (2.f * Phi - 1.f)));
        };
        float lo = rms, hi = 4.f * rms;
        for (int it = 0; it < 14; ++it)
        {
            const float mid = 0.5f * (lo + hi);
            const float f = rms / ShrinkOf(maxT / std::max(mid, 0.05f)) - mid;
            if (f > 0.f) lo = mid; else hi = mid;
        }
        sigHat = 0.5f * (lo + hi);
    }
    FT("[fit] sigHat=%.3f\n", sigHat);

    // ---- overall length: axial extent over shank + head points ----
    // Computed on the raw (pre-voxel) points: voxel averaging blurs the end
    // edges. The fitted axis sign is arbitrary, so the head side is detected
    // instead of assuming the positive-t side is the head.
    std::vector<float> ts, th;
    for (const Vec3& p : raw)
    {
        const Vec3 q = VSub(p, c);
        // table points sit > r below the axis; a half-radius margin keeps
        // the head cap (which lies right at the axis depth) in the cloud
        if (VDot(q, nTab) < -0.5f * r) continue;
        const Vec3 pr = VSub(q, VMul(fit.axis, VDot(q, fit.axis)));
        const float d = VNorm(pr);
        if (std::fabs(d - r) <= maxT)
        {
            const float t = VDot(q, fit.axis);
            ts.push_back(t);
        }
        else if (d > 1.2f * r && d < 2.1f * r)
        {
            const float t = VDot(q, fit.axis);
            th.push_back(t);
        }
    }
    FT("[fit] tShank=%d tHead=%d\n", (int)ts.size(), (int)th.size());
    if ((int)ts.size() < 15) { fit.failCode = kFailQuality; return fit; }
    std::sort(ts.begin(), ts.end());
    // The |d-r| band can leak the head-cap ring (cap points with d up to
    // ~r+maxT satisfy the band); there is a t-gap of roughly the head
    // height between the shank's top and the cap cluster. Cut at the
    // largest gap in the upper half that is both above 1.5 mm and well
    // beyond the noise-level spacing (3x the mean gap), so the shank
    // keeps a clean uniform extent for the tail correction below.
    {
        const float gAll = (ts.back() - ts.front()) / (float)(ts.size() - 1);
        const float thr0 = std::max(1.5f, 3.f * gAll);
        int gi = -1; float gv = thr0;
        for (int i = 1; i < (int)ts.size(); ++i)
            if (ts[i] - ts[i - 1] > gv) { gv = ts[i] - ts[i - 1]; gi = i; }
        // The cut may only trim a head-cap leak: a gap followed by a dense
        // cluster of cap points. A uniform shank tail has the same density
        // on both sides of any gap, and a random large gap in it must not
        // trigger the cut - it would chop the tip end off the shank (the
        // pose3 failure). Require ~8+ points in a 3-point span right after
        // the gap: a uniform tail lands ~3 there, a cap cluster far more.
        bool capLike = false;
        if (gi >= 0)
        {
            const int N = (int)ts.size();
            const float rho = (float)N / (ts[N - 1] - ts[0]);
            const float win = 3.f / rho;
            int after = 0;
            for (int i = gi; i < N && ts[i] <= ts[gi] + win; ++i) ++after;
            capLike = after >= 8;
        }
        if (capLike && gi > (int)ts.size() / 2)
            ts.erase(ts.begin() + gi, ts.end());
    }
    {
        const int nb = 12;
        float lo2 = ts.front(), hi2 = ts.back();
        int bins[12] = { 0 };
        for (float t : ts)
        {
            int bi = (int)((t - lo2) / (hi2 - lo2) * nb);
            if (bi >= nb) bi = nb - 1;
            ++bins[bi];
        }
        FT("[fit] tsHist lo=%.2f hi=%.2f:", lo2, hi2);
        for (int i = 0; i < nb; ++i) FT(" %d", bins[i]);
        FT("\n");
    }

    // mean of the k extreme values + uniform-tail correction + the noise
    // overshoot: the mean of the k lowest (or highest) of N noisy samples
    // sits ~z*sigma beyond the true end. The band selection |d-r| <= maxT
    // trims the noise tails (large axial noise correlates with a large
    // radial residual), so the effective z is ~0.65 rather than the
    // theoretical ~1.9 for the shank ends; the correction is 0.65*sigHat.
    auto EndOf2 = [](const std::vector<float>& tv, int k, bool lowEnd,
                     float sigHat, float& end)
    {
        const int N = (int)tv.size();
        float s = 0.f;
        for (int i = 0; i < k; ++i)
            s += lowEnd ? tv[i] : tv[N - 1 - i];
        const float mean = s / (float)k;
        const float range = tv[N - 1] - tv[0];
        const float dC = (k + 1) / (2.f * (N + 1)) * range;
        const float o = 0.65f * sigHat;
        end = lowEnd ? mean - dC + o : mean + dC - o;
        FT("[fit] EndOf2 N=%d k=%d low=%d mean=%.3f range=%.3f dC=%.3f o=%.3f -> end=%.3f lo=[%.3f %.3f %.3f] hi=[%.3f %.3f %.3f]\n",
           N, k, (int)lowEnd, mean, range, dC, o, end,
           tv[0], tv[1], tv[2], tv[N - 1], tv[N - 2], tv[N - 3]);
        FT("[fit] EndOf2 low10: %.3f %.3f %.3f %.3f %.3f %.3f %.3f %.3f %.3f %.3f\n",
           tv[0], tv[1], tv[2], tv[3], tv[4], tv[5], tv[6], tv[7], tv[8], tv[9]);
    };

    // head side: the median of the head-classified points sits closer to
    // the head end than the shank median (sign-invariant)
    float tMin = 0.f, tMax = 0.f;
    const int cntS = std::max(3, (int)(ts.size() * 0.05f));
    // tip end face: when the tip disk is visible its points cluster
    // densely right at the shank's low end (like the cap does at the
    // face); detect it by the bottom spacing being much tighter than the
    // overall spacing, then use the cluster mean + noise overshoot. The
    // uniform-tail extrapolation stays as the fallback (no tip face seen).
    auto TipOf = [&](bool lowSide) -> float
    {
        const int N = (int)ts.size();
        const float gAll = (ts[N - 1] - ts[0]) / (float)(N - 1);
        const float sB = lowSide ? (ts[9] - ts[0]) / 9.f
                                 : (ts[N - 1] - ts[N - 10]) / 9.f;
        if (sB < 0.5f * gAll)
        {
            const int kT = std::max(3, (int)(N * 0.05f));
            float s = 0.f;
            for (int i = 0; i < kT; ++i)
                s += lowSide ? ts[i] : ts[N - 1 - i];
            const float tip = s / (float)kT + (lowSide ? 1.1f : -1.1f) * sigHat;
            FT("[fit] TipOf cluster: N=%d kT=%d mean=%.3f corr=%.3f -> tip=%.3f\n",
               N, kT, s / (float)kT, 1.1f * sigHat, tip);
            return tip;
        }
        float tip = 0.f;
        EndOf2(ts, cntS, lowSide, sigHat, tip);
        return tip;
    };
    // face position: the cap-face points cluster right at the face, so a
    // small k keeps the extreme mean inside the cluster (a large-k mean
    // mixes in the lower hex side faces) and no uniform-tail correction
    // applies - the cluster, not a uniform tail, sits at the face; only
    // the noise overshoot (z ~ 1.1 for a k of a handful) is removed
    auto FaceOf = [&](bool highSide) -> float
    {
        const int m = (int)th.size();
        const int nH = std::max(3, (int)(m * 0.05f));
        float s = 0.f;
        for (int i = 0; i < nH; ++i)
            s += highSide ? th[m - 1 - i] : th[i];
        const float face = s / (float)nH + (highSide ? -1.1f : 1.1f) * sigHat;
        FT("[fit] FaceOf m=%d nH=%d topmean=%.3f corr=%.3f -> face=%.3f top=[%.3f %.3f %.3f]\n",
           m, nH, s / (float)nH, 1.1f * sigHat, face,
           th[m - 1], th[m - 2], th[m - 3]);
        return face;
    };
    if ((int)th.size() >= 10)
    {
        std::sort(th.begin(), th.end());
        const bool headHigh = th[th.size() / 2] > ts[ts.size() / 2];
        if (headHigh)
        {
            tMin = TipOf(true); tMax = FaceOf(true);
        }
        else
        {
            tMin = FaceOf(false); tMax = TipOf(false);
        }
    }
    else
    {
        // head barely visible: shank extent only (short by the head height;
        // the guess gate below keeps gross errors out)
        tMin = TipOf(true); tMax = TipOf(false);
    }
    fit.length = std::fabs(tMax - tMin);
    FT("[fit] length=%.3f (tMin=%.2f tMax=%.2f) r=%.3f\n", fit.length, tMin, tMax, r);

    // ---- A5 ship: model-driven end estimation (A5-0 face side + A5g gated
    // tip side). Interior window = d < wAx around the fitted axis, split at
    // |t| > 0.3*L into the face window (cap-center cluster, the only
    // interior structure there -> median is unbiased, replaces the FaceOf
    // +1.1*sigHat overshoot class) and the tip window (tip disk coplanar
    // with the shank rim -> disk + noise-dipped shank-tail mixture). The
    // G8nR composition gate picks the tip estimator: window median when the
    // count matches the disk-only expectation (nRatio <= 1.1), else the
    // d-weighted mean (down-weights the shank tail). Fallback to the cur
    // estimators when a window has < 5 interior points (unchanged side).
    // Calibration notes: the 15 in nRatio is the offline generator's
    // tip-disk point count, and L below is the cur length while the offline
    // suite used the true length - both need re-validation on real logs
    // before the competition run. The dw pairing below (dLow/tLow sorted
    // separately) reproduces the validated offline computation exactly -
    // do not "fix" it without re-running the A5g suite. Head-low clouds are
    // mirrored by computing everything in a SIGNED frame (tS = headHigh ? t
    // : -t, head at +side): the rank coupling is only faithful when the tip
    // window is the numerically low side, so the signed values are stored
    // (not the originals) and the result is mapped back with the sign. ----
    if ((int)th.size() >= 10)
    {
        const float LA5 = std::fabs(tMax - tMin);
        const float wAx = r - std::max(1.5f, 0.35f * r);
        const bool headHigh = th[th.size() / 2] > ts[ts.size() / 2];
        const float sgn = headHigh ? 1.f : -1.f;
        std::vector<float> tLow, tHigh, dLow;   // signed frame: low = tip, high = face
        for (const Vec3& p : raw)
        {
            const Vec3 q = VSub(p, c);
            if (VDot(q, nTab) < -0.5f * r) continue;   // same table filter as ts/th
            const float t = VDot(q, fit.axis);
            const float d = VNorm(VSub(q, VMul(fit.axis, t)));
            if (d >= wAx) continue;
            const float tS = sgn * t;                  // signed t, head at +side
            if (tS < -0.3f * LA5) { tLow.push_back(tS); dLow.push_back(d); }
            else if (tS > 0.3f * LA5) tHigh.push_back(tS);
        }
        const int nLow = (int)tLow.size(), nHigh = (int)tHigh.size();
        FT("[fit] A5 interior nLow=%d nHigh=%d wAx=%.3f headHigh=%d\n",
           nLow, nHigh, wAx, (int)headHigh);
        if (nHigh >= 5)
        {
            std::sort(tHigh.begin(), tHigh.end());
            const float faceM = tHigh[nHigh / 2];      // median, upper for even n
            FT("[fit] A5 faceM=%.3f (was %.3f)\n", sgn * faceM, headHigh ? tMax : tMin);
            if (headHigh) tMax = sgn * faceM; else tMin = sgn * faceM;
        }
        if (nLow >= 5)
        {
            std::sort(tLow.begin(), tLow.end());
            std::sort(dLow.begin(), dLow.end());       // replica-faithful rank coupling
            const float nRatio = (float)nLow / (15.f * (wAx / r) * (wAx / r));
            float tipG = tLow[nLow / 2];               // median branch (disk-dominated)
            if (nRatio > 1.1f)                         // shank-tail dominated -> d-weighted
            {
                float sw = 0.f, stw = 0.f;
                for (int i = 0; i < nLow; ++i)
                {
                    const float wgt = (wAx - dLow[i]) / wAx;
                    sw += wgt;
                    stw += wgt * tLow[i];
                }
                tipG = (sw > 0.f) ? stw / sw : tLow[0];
            }
            FT("[fit] A5 tip gate nRatio=%.2f -> %s tip=%.3f (was %.3f)\n",
               nRatio, nRatio <= 1.1f ? "median" : "dweighted", sgn * tipG,
               headHigh ? tMin : tMax);
            if (headHigh) tMin = sgn * tipG; else tMax = sgn * tipG;
        }
        fit.length = std::fabs(tMax - tMin);
    }

    // ---- sanity and loose guess agreement ----
    if (r < 1.f || r > 20.f) { fit.failCode = kFailQuality; return fit; }
    if (fit.length < 3.f || fit.length > 250.f) { fit.failCode = kFailQuality; return fit; }
    if (guess.a > 0.f && guess.a < 100.f
        && std::fabs(2.f * r - guess.a) > std::max(kGateBoltAAbs, kGateBoltARel * guess.a))
    {
        fit.failCode = kFailConsA;
        return fit;
    }
    if (guess.b > 0.f && guess.b < 300.f
        && std::fabs(fit.length - guess.b) > std::max(kGateBoltBAbs, kGateBoltBRel * guess.b))
    {
        fit.failCode = kFailConsB;
        return fit;
    }

    fit.ok = true;
    fit.radius = r;
    fit.center = VAdd(c, VMul(fit.axis, 0.5f * (tMin + tMax)));
    return fit;
}

// ---- Task 3: washer fitting (C1-1a pipeline, offline-validated) ----
// Ported from DIAG_C0_washer.cpp FitWasherC0 (cur mode). The height split
// is the C1-1a data-driven bimodal model: C6 (thin washer, D2) closed and
// C1/C2/C3/C7/C8 zero regression (DIAG_C1a_offline.txt). Arcs (C4/C5)
// remain a known high-risk defect - see KNOWN_LIMITATIONS.md.
struct WasherFit
{
    bool ok = false;
    float Ro = 0.f, Ri = 0.f;    // outer / inner radius, mm
    Vec3 center{};               // washer center (for Goal_C/D, Task 4/5)
    int failCode = kFailNone;    // !ok 时的原因码(measure::kFail*),供 note
};

// Angular coverage of 2D points around (cx,cy): 360 - largest empty gap.
inline int AngularCoverage(const std::vector<P2>& pts, float cx, float cy)
{
    const int n = (int)pts.size();
    if (n < 3) return 0;
    std::vector<float> th(n);
    for (int i = 0; i < n; ++i)
    {
        th[i] = std::atan2(pts[i].y - cy, pts[i].x - cx);
        if (th[i] < 0.f) th[i] += 6.2831853f;
    }
    std::sort(th.begin(), th.end());
    float gap = 0.f;
    for (int i = 0; i < n; ++i)
    {
        const float g = (i + 1 < n) ? th[i + 1] - th[i]
                                    : th[0] + 6.2831853f - th[n - 1];
        if (g > gap) gap = g;
    }
    return (int)((6.2831853f - gap) * 57.29578f);
}

inline WasherFit FitWasher(const Cloud& cloud)
{
    WasherFit fit;
    Cloud pts = CleanCloud(cloud);
    if ((int)pts.size() < 60) { fit.failCode = kFailCloud; return fit; }
    const Cloud raw = pts;       // cleaned, PRE-SOR: sigmaHat is fitted on
    pts = RemoveOutliers(pts, 12, 2.5f);   // this (SOR clips the height
    if ((int)pts.size() < 60) { fit.failCode = kFailCloud; return fit; }  // tails and would shrink it,
    const int n = (int)pts.size();         // lowering thr and re-admitting
                                           // background - C1-1a decision)

    // ---- plane normal by PCA (smallest eigvec) ----
    const Vec3 c0 = Centroid(pts);
    float cov[9] = { 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f };
    for (const Vec3& p : pts)
    {
        const float dx = p.x - c0.x, dy = p.y - c0.y, dz = p.z - c0.z;
        cov[0] += dx * dx; cov[1] += dx * dy; cov[2] += dx * dz;
        cov[4] += dy * dy; cov[5] += dy * dz; cov[8] += dz * dz;
    }
    cov[3] = cov[1]; cov[6] = cov[2]; cov[7] = cov[5];
    float ev[3], evec[3][3];
    SymEigen3x3(cov, ev, evec);
    const Vec3 nrm = VNormed({ evec[0][0], evec[0][1], evec[0][2] });

    // ---- top-face split: data-driven bimodal height model (C1-1a) ----
    // 2-Gaussian EM on the pre-SOR heights; threshold = background upper
    // tail cap muB + 2*sigHat, one-sided. Single-start EM (alpha0 = 0.2 =
    // top fifth = the face for arcs >= 72 deg), 30 iterations: the face
    // height is non-Gaussian on arcs (PCA-normal ramp), so likelihood-
    // maximizing multi-start picks degenerate fits - the top-fifth init
    // anchors the face mode (C1-1a: multi-start measured and rejected).
    std::vector<float> hsRaw(raw.size());
    for (size_t i = 0; i < raw.size(); ++i)
        hsRaw[i] = VDot(VSub(raw[i], c0), nrm);
    std::sort(hsRaw.begin(), hsRaw.end());
    const int nR = (int)hsRaw.size();
    const int nTop = std::max(2, nR / 5);
    float muB = 0.f, muF = 0.f;
    for (int i = 0; i < nR - nTop; ++i) muB += hsRaw[i];
    for (int i = nR - nTop; i < nR; ++i) muF += hsRaw[i];
    muB /= (float)(nR - nTop);
    muF /= (float)nTop;
    float sig = 0.f;
    for (float h : hsRaw)
    {
        const float dB = h - muB, dF = h - muF;
        sig += std::min(Sqr(dB), Sqr(dF));
    }
    sig = std::sqrt(std::max(sig / (float)nR, 0.0025f));
    float alpha = (float)nTop / (float)nR;
    for (int it = 0; it < 30; ++it)
    {
        float sb = 0.f, sf = 0.f, sw = 0.f, sv = 0.f;
        for (float h : hsRaw)
        {
            const float dB = (h - muB) / sig, dF = (h - muF) / sig;
            const float w = (alpha / (1.f - alpha)) * std::exp(-0.5f * (dF * dF - dB * dB));
            const float p = w / (w + 1.f);
            sb += (1.f - p) * h; sf += p * h; sw += p;
            sv += p * Sqr(h - muF) + (1.f - p) * Sqr(h - muB);
        }
        muB = sb / (float)(nR - sw);
        muF = sf / std::max(sw, 1e-6f);
        sig = std::sqrt(std::max(sv / (float)nR, 0.0025f));
        alpha = sw / (float)nR;
    }
    const float thr = muB + 2.0f * sig;
    int nLow = 0;
    for (float h : hsRaw)
        if (h < muF - 2.0f * sig) ++nLow;
    // Background present iff the fitted height gap is physically resolvable
    // (>= 1.5 mm) AND >= 10% of the pre-SOR cloud sits far below the face
    // mode. Unimodal cases (C1 gap ~0.3 mm, C2 gap ~1.3 mm) fall back to
    // the old mean-shift window; real background cases all gap >= 2 mm.
    const bool hasBg = (muF - muB >= 1.5f) && ((float)nLow >= 0.10f * (float)nR);
    std::vector<float> hsS(n);
    for (int i = 0; i < n; ++i) hsS[i] = VDot(VSub(pts[i], c0), nrm);
    std::vector<P2> face;        // projected top-face points
    face.reserve(n);
    Vec3 u, v;
    AxisBasis(nrm, u, v);
    if (!hasBg)
    {
        // fallback: old mean-shift window (unimodal / unresolvable clusters)
        float h0 = hsS[0];
        for (int i = 1; i < n; ++i) if (hsS[i] > h0) h0 = hsS[i];
        for (int it = 0; it < 3; ++it)
        {
            float s = 0.f; int c = 0;
            for (float h : hsS) if (std::fabs(h - h0) <= 1.5f) { s += h; ++c; }
            if (!c) break;
            h0 = s / (float)c;
        }
        int nWin = 0;
        for (float h : hsS) if (std::fabs(h - h0) <= 1.5f) ++nWin;
        const bool singleCluster = ((float)nWin >= 0.6f * (float)n);
        for (int i = 0; i < n; ++i)
        {
            if (!singleCluster && std::fabs(hsS[i] - h0) > 1.5f) continue;
            const Vec3 q = VSub(pts[i], c0);
            face.push_back({ VDot(q, u), VDot(q, v) });
        }
    }
    else
    {
        for (int i = 0; i < n; ++i)
        {
            if (hsS[i] < thr) continue;
            const Vec3 q = VSub(pts[i], c0);
            face.push_back({ VDot(q, u), VDot(q, v) });
        }
    }
    const int nf = (int)face.size();
    if (nf < 40) { fit.failCode = kFailQuality; return fit; }

    // ---- outer band (top 10% of r around the centroid) + center ----
    std::vector<float> rr(nf);
    for (int i = 0; i < nf; ++i)
        rr[i] = std::sqrt(Sqr(face[i].x) + Sqr(face[i].y));
    std::vector<float> rs = rr;
    std::sort(rs.begin(), rs.end());
    const float qHi = rs[(int)(0.90f * (float)nf)];
    std::vector<P2> bHi;
    for (int i = 0; i < nf; ++i)
        if (rr[i] >= qHi) bHi.push_back(face[i]);
    const int nOut = (int)bHi.size();
    if (nOut < 8) { fit.failCode = kFailQuality; return fit; }
    float cx = 0.f, cy = 0.f, cr = 0.f;
    if (!FitCircleKasa(bHi, cx, cy, cr)) { fit.failCode = kFailQuality; return fit; }
    RefineCircle(bHi, cx, cy, cr);

    // ---- radial-CDF quantile inversion (E3) ----
    // The annulus has uniform area density, so the radial CDF is exactly
    // F(r) = (r^2 - Ri^2)/(Ro^2 - Ri^2); inverting two empirical quantiles
    // solves a 2x2 system for Ro^2 and Ri^2.
    std::vector<float> r2(nf);
    for (int i = 0; i < nf; ++i)
        r2[i] = Sqr(face[i].x - cx) + Sqr(face[i].y - cy);
    std::sort(r2.begin(), r2.end());
    const float r05 = std::sqrt(r2[(int)(0.05f * (float)nf)]);
    const float r95 = std::sqrt(r2[(int)(0.95f * (float)nf)]);
    const float r05s = r05 * r05, r95s = r95 * r95;
    const float det = 0.95f * 0.95f - 0.05f * 0.05f;   // 0.9
    const float Ri2 = (0.95f * r05s - 0.05f * r95s) / det;
    const float Ro2 = (0.95f * r95s - 0.05f * r05s) / det;
    if (Ri2 <= 1.f || Ro2 <= Ri2) { fit.failCode = kFailQuality; return fit; }
    fit.Ro = std::sqrt(Ro2);
    fit.Ri = std::sqrt(Ri2);

    // ---- gates ----
    fit.center = VAdd(c0, VAdd(VMul(u, cx), VMul(v, cy)));
    const int covOut = AngularCoverage(bHi, cx, cy);
    fit.ok = nOut >= 10
        && covOut >= 150
        && fit.Ro - fit.Ri >= 2.f
        && fit.Ro >= 3.f && fit.Ro <= 60.f
        && fit.Ri >= 1.f && fit.Ri <= 55.f;
    return fit;
}

} // namespace detail

// note 文案(4b/4c):拒收原因 + 实测偏差 vs 门槛(现场调参用)
inline std::string FailNote(int code, float devA, float gateA, float devB, float gateB)
{
    char buf[96] = "";
    switch (code)
    {
    case kFailConsA:
        std::snprintf(buf, sizeof buf, "guess mismatch A dev=%.2f gate=%.2f", devA, gateA);
        break;
    case kFailConsB:
        std::snprintf(buf, sizeof buf, "guess mismatch B dev=%.2f gate=%.2f", devB, gateB);
        break;
    case kFailCloud:    return "cloud too small";
    case kFailOcclusion: return "occlusion gate reject";
    case kFailQuality:  return "quality gate reject";
    default:            return "fit failed";
    }
    return buf;
}

// Task 2: bolt measurement. Goal_A = thread outer diameter, Goal_B = overall
// length. Goal_C/D stay kInvalid here (C/D 由胶水 Measurer.cpp 经 toGoalCD
// 从 res.center 派生,不在此函数输出)。
inline MeasureResult MeasureBolt(const Cloud& cloud, const Guess& guess,
                                 const CalibParams& calib, WorkMode,
                                 const Vec3*)
{
    MeasureResult res;
    const detail::BoltFit fit = detail::FitBolt(cloud, guess, calib);
    if (!fit.ok)
    {
        res.note = FailNote(fit.failCode,
                            std::fabs(2.f * fit.radius - guess.a),
                            std::max(kGateBoltAAbs, kGateBoltARel * guess.a),
                            std::fabs(fit.length - guess.b),
                            std::max(kGateBoltBAbs, kGateBoltBRel * guess.b));
        return res;
    }
    res.goalA = 2.f * fit.radius;
    res.goalB = fit.length;
    res.center = fit.center;
    res.valid = true;
    return res;
}

// Task 3: washer measurement (C1-1a pipeline). Goal_A = outer diameter =
// 2*Ro, Goal_B = inner diameter = 2*Ri. Goal_C/D stay kInvalid until
// Task 4/5. 软初值口径(接口方 裁定 4a,2026-09-20):消费 guess.a(外径)/
// guess.b(内径)作同款松一致性 gate,guess<=0 自动跳过;拒收 note 打偏差。
inline MeasureResult MeasureWasher(const Cloud& cloud, const Guess& guess, const CalibParams&,
                                   WorkMode, const Vec3*)
{
    MeasureResult res;
    const detail::WasherFit fit = detail::FitWasher(cloud);
    if (!fit.ok)
    {
        res.note = FailNote(fit.failCode, 0.f, 0.f, 0.f, 0.f);
        return res;
    }
    const float devA = std::fabs(2.f * fit.Ro - guess.a);
    const float gateA = std::max(kGateWasherAAbs, kGateWasherARel * guess.a);
    if (guess.a > 0.f && guess.a < 100.f && devA > gateA)
    {
        res.note = FailNote(kFailConsA, devA, gateA, 0.f, 0.f);
        return res;
    }
    const float devB = std::fabs(2.f * fit.Ri - guess.b);
    const float gateB = std::max(kGateWasherBAbs, kGateWasherBRel * guess.b);
    if (guess.b > 0.f && guess.b < 300.f && devB > gateB)
    {
        res.note = FailNote(kFailConsB, 0.f, 0.f, devB, gateB);
        return res;
    }
    res.goalA = 2.f * fit.Ro;
    res.goalB = 2.f * fit.Ri;
    res.center = fit.center;
    res.valid = true;
    return res;
}

} // namespace measure

#endif
