// Measurer.cpp - glue between the pipeline (crc::DetectObj) and the
// measurement core (measure::Fit*/Measure*), per 设计_集成C §4 and 接口方's
// boundary mapping (接上游.txt §二.3):
//   入:   guess.a = obj.guess.valid ? (float)obj.guess.A : measure::kInvalid;
//   出(成功): obj.meas = {A,B,C,D, true, rms}; stage = Measured;
//   出(失败): 只写 meas.valid=false + stage=Failed + note,绝不把 -1.0 写进 meas.A~D;
//   C/D: calib.toGoalCD()(不自己写投影); 轮次: AppConfig::measureMode()(init 时存)。
// 逐目标独立裁决: 一个目标 Failed 不废同帧其他目标(接口方 一.6)。
#include "Measurer.h"

#include "measure_core.h"
#include "measure_fit.h"

namespace crc {
namespace {

// team crc::CalibParams → measure::CalibParams。拟合只消费桌面法向 nTab
// (R 第三行, measure_fit.h FitBolt) 与桌面高度 t[2]:
//   axis_z = cross(axis_x, axis_y)(通用式,无倾斜时退化 (0,0,1))
//   t      = -R·origin(原点映射到桌面系 0 点;无倾斜时 t[2] = -originZ)
// 与 T4b 的"我们→team"方向(applyRotatedTable 口径)互逆,θ=0/±30/−12.5 已验证。
measure::CalibParams ToMeasureCalib(const crc::CalibParams& c)
{
    measure::CalibParams m;
    m.fx = (float)c.fx; m.fy = (float)c.fy; m.cx = (float)c.cx; m.cy = (float)c.cy;
    // axis_x / axis_y 逐分量照抄
    m.R[0] = (float)c.axisXX; m.R[1] = (float)c.axisXY; m.R[2] = (float)c.axisXZ;
    m.R[3] = (float)c.axisYX; m.R[4] = (float)c.axisYY; m.R[5] = (float)c.axisYZ;
    // axis_z = axis_x × axis_y
    m.R[6] = m.R[1] * m.R[5] - m.R[2] * m.R[4];
    m.R[7] = m.R[2] * m.R[3] - m.R[0] * m.R[5];
    m.R[8] = m.R[0] * m.R[4] - m.R[1] * m.R[3];
    // t = -R·origin
    const double ox = c.originX, oy = c.originY, oz = c.originZ;
    m.t[0] = -(float)(m.R[0] * ox + m.R[1] * oy + m.R[2] * oz);
    m.t[1] = -(float)(m.R[3] * ox + m.R[4] * oy + m.R[5] * oz);
    m.t[2] = -(float)(m.R[6] * ox + m.R[7] * oy + m.R[8] * oz);
    return m;
}

class Measurer final : public IMeasurer
{
public:
    // 管线无状态: 只存轮次口径(判轮次唯一入口 = cfg.measureMode(),README 口径)。
    bool init(const AppConfig& cfg, const CalibParams&, std::string*) override
    {
        mode_ = cfg.measureMode();
        return true;
    }

    // 返回语义: 失败是逐目标的(stage=Failed + note),接口本身无失败路径,
    // 因此固定返回 true;调用方逐目标看 obj.stage / obj.note。
    bool measure(const CloudPool& pool, const CalibParams& calib,
                 DetectObjList& objs) override
    {
        const measure::CalibParams mcalib = ToMeasureCalib(calib);
        const measure::WorkMode wm = (mode_ == MeasureMode::Dynamic)
                                          ? measure::WorkMode::Dynamic
                                          : measure::WorkMode::Static;

        for (DetectObj& obj : objs)
        {
            // 类别映射由 检测模块 在检测阶段完成(goalId 字段),这里只消费,禁 static_cast。
            if (obj.goalId != GoalId::Bolt && obj.goalId != GoalId::Washer)
            {
                obj.meas.valid = false;              // A~D 保持 0.0
                obj.stage = Stage::Failed;
                obj.note = "unknown goal";
                continue;
            }

            // 入: 点云池索引 → 相机系 mm 云;guess 边界翻译(valid=false → kInvalid)。
            const CloudBuffer& buf = pool.get(obj.cloudSlot);
            measure::Cloud cloud;
            cloud.reserve(buf.size());
            for (const CloudPoint& p : buf)
                cloud.push_back({ p.x, p.y, p.z });

            measure::Guess g;
            g.a = obj.guess.valid ? (float)obj.guess.A : measure::kInvalid;
            g.b = obj.guess.valid ? (float)obj.guess.B : measure::kInvalid;
            // guess.C/D 管线暂不消费(垫片高度基准等 turntable_z,设计C §6)

            const measure::MeasureResult res =
                (obj.goalId == GoalId::Bolt)
                    ? measure::MeasureBolt(cloud, g, mcalib, wm, nullptr)
                    : measure::MeasureWasher(cloud, g, mcalib, wm, nullptr);

            if (!res.valid)
            {
                obj.meas.valid = false;              // A~D 保持 0.0,绝不写 -1.0
                obj.stage = Stage::Failed;
                obj.note = res.note.empty() ? "fit failed" : res.note;
                continue;
            }

            // C/D: 拟合中心(相机系)→ 团队 toGoalCD(不自己写投影)。
            double c = 0.0, d = 0.0;
            calib.toGoalCD(crc::Vec3{ (double)res.center.x, (double)res.center.y,
                                      (double)res.center.z },
                           mode_, &c, &d);

            obj.meas.A = (double)res.goalA;
            obj.meas.B = (double)res.goalB;
            obj.meas.C = c;
            obj.meas.D = d;
            obj.meas.rms = (double)res.rms;          // 暂 0,见 设计_集成C §1/§6b
            obj.meas.valid = true;
            obj.stage = Stage::Measured;
            obj.note = "rms 未实现";                  // 成功路径可识别标记(设计C §4.3)
        }
        return true;
    }

private:
    MeasureMode mode_ = MeasureMode::Static;
};

}  // namespace

IMeasurer* createMeasurer() { return new Measurer(); }

}  // namespace crc
