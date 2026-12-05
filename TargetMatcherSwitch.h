#ifndef TARGET_MATCHER_SWITCH_H
#define TARGET_MATCHER_SWITCH_H

#include "Constants.h"
#include "Debouncer.h"
#include "MathUtils.h"
#include "TargetMatcher.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numbers>
#include <optional>
#include <vector>

// 视觉相位量测噪声标准差，单位度；调参时越大越平滑但越滞后。
inline constexpr double kPHASE_MEASURE_STD_DEG = 1.0;
// 相位过程噪声强度，rad^2/s。
inline constexpr double kPHASE_PROCESS_NOISE = 4e-4;
// 角速度修正量的随机游走强度，(rad/s)^2/s；角速度切换时靠它快速跟上。
inline constexpr double kRATE_PROCESS_NOISE = 1;
// 单目标连续出现多久后视为机械状态已重置。
inline constexpr int kSINGLE_TARGET_RESET_FRAMES = 35;
//补发间隔
inline constexpr int kSWITCH_SHOT_WAIT_MS = 400;
// 同一目标未命中时最多补发到这个发数，之后等目标变化，避免目标切换后弹仓打空。
inline constexpr int kSWITCH_MAX_SHOTS_PER_TARGET = 1;

// 通过观察“目标跳变”确认命中的五槽位匹配器。
// 这里只负责选择目标和记录 active 状态，不计算角速度、提前量或火控。
class TargetMatcherSwitch
{
public:
    void initialize(const frc::Translation3d& modelCenter,
                    const frc::Translation3d& firstPosition,
                    bool anti,
                    int now)
    {
        center_ = modelCenter;
        lastUpdateAt_ = now;
        anti_ = anti;
        reset();

        const auto rotation = posToAngle(firstPosition);
        if (!rotation)
        {
            initialized_ = false;
            return;
        }

        initialized_ = true;
        phaseFilter_.init(rotation->Radians().value());
        applyPhaseToSlots();
    }

    // 圆心拟合持续变化时同步更新画面和角度匹配使用的圆心。
    void updateCenter(const frc::Translation3d& modelCenter)
    {
        center_ = modelCenter;
    }

    // 每帧输入当前可见的 1～2 个目标，返回本帧允许瞄准的目标。
    std::optional<frc::Translation3d> selectAndUpdate(
        const std::vector<frc::Translation3d>& positions,
        int now = 0,
        double omega = 0.0)
    {
        canFire_ = false;

        // 五个槽位先随角速度旋转，再用当前观测角度修正预测位置。
        advanceRotations(now, omega);

        // 只有连续看到单目标达到要求帧数，才把它视为新一轮的开始。
        const bool single = positions.size() == 1;
        if (single && !singleRaw_)
            singleStartedAt_ = now;
        singleRaw_ = single;
        const bool singleStable = singleTargetDebouncer_.update(single);
        // 只保护单目标出现之后才击发的记录，否则第一发会丢；
        // 更早的击发记录属于上一轮，必须一起清掉，不能因为它还没结算就跳过重置。
        if (!singleStable_ && singleStable && lastShotAt_ < singleStartedAt_)
            resetRoundState();
        singleStable_ = singleStable;

        // 原能量机关规则最多同时有效观察两个目标；异常数量不参与选择。
        // 等待跳变期间丢帧要保留上一帧可见的靶，恢复后才能按靶号变化判命中。
        if (positions.empty() || positions.size() > 2)
        {
            if (!pendingShot_)
                previousIndices_ = {-1, -1};
            return std::nullopt;
        }
        syncAngles(positions);

        const auto indices = matchPositions(positions);
        if (!indices)
        {
            if (!pendingShot_)
                previousIndices_ = {-1, -1};
            return std::nullopt;
        }
        lastValidIndices_ = *indices;

        if (pendingShot_)
        {
            const int elapsedMs = now - pendingShot_->firedAt;
            const int shotIndex = static_cast<int>(pendingShot_->targetIndex);
            const int refreshed = findRefreshedInactive(
                *indices, pendingShot_->visibleAtFire);
            const bool shotStillLit = containsIndex(*indices, shotIndex);
            if (shotStillLit)
                pendingShot_->lastSeenAt = now;

            // 命中条件是充要的：原目标仍亮，且出现击发时不在画面里的新目标。与耗时无关，
            // 弹丸飞行或灯效切换再慢、中间丢帧，只要原目标没熄灭就一直等。
            const bool hit = refreshed >= 0 && shotStillLit;
            if (hit)
            {
                targets_[pendingShot_->targetIndex].active = true;
                pendingShot_.reset();
                shotTarget_.reset();
                shotCount_ = 0;
                if (allActive())
                    resetRoundState();
                selectedIndex_ = refreshed;
                previousIndices_ = *indices;
                canFire_ = true;
                return positionForIndex(*indices, positions, refreshed);
            }

            if (elapsedMs < kSWITCH_SHOT_WAIT_MS)
            {
                previousIndices_ = *indices;
                // 新目标已亮但原目标这一帧没看到：可能是漏检，也可能是超时切换，先跟随新目标不击发。
                if (refreshed >= 0)
                    return positionForIndex(*indices, positions, refreshed);
                // 没有下一个目标时继续跟随已击发目标，避免云台过早移动带偏弹道。
                return positionForIndex(*indices, positions, shotIndex);
            }

            // 窗口结束后允许补发，但继续保留记录等命中；原目标连续熄灭一个窗口才视为超时切换。
            if (!shotStillLit && now - pendingShot_->lastSeenAt >= kSWITCH_SHOT_WAIT_MS)
                pendingShot_.reset();
        }

        // 已击发目标熄灭后重新亮起，视为新目标，重新计数。
        // 仍在等待跳变时只是漏检一帧，不能清掉计数，否则会重复击发或覆盖待确认记录。
        if (shotTarget_ && !pendingShot_ && !containsIndex(*indices, static_cast<int>(*shotTarget_)))
        {
            shotTarget_.reset();
            shotCount_ = 0;
        }

        const int selected = chooseInactiveTarget(*indices);
        previousIndices_ = *indices;
        if (selected < 0)
            return std::nullopt;
        const bool exhausted =
            shotTarget_ && *shotTarget_ == static_cast<std::size_t>(selected) &&
            shotCount_ >= kSWITCH_MAX_SHOTS_PER_TARGET;
        selectedIndex_ = static_cast<std::size_t>(selected);
        canFire_ = !exhausted;
        return positionForIndex(*indices, positions, selected);
    }

    // 本帧返回的目标是否允许击发；等待跳变窗口内和补发打满后为 false，但仍会继续跟随目标。
    bool canFire() const
    {
        return canFire_;
    }

    // 火控实际击发后调用，开启 0.6s 的“等待跳变”窗口。
    void markFired(int now)
    {
        if (!recordHitTargets_ || !selectedIndex_ ||
            *selectedIndex_ >= targets_.size())
        {
            return;
        }

        lastFiredIndex_ = selectedIndex_;
        lastShotAt_ = now;
        if (shotTarget_ == selectedIndex_)
        {
            ++shotCount_;
        }
        else
        {
            shotTarget_ = selectedIndex_;
            shotCount_ = 1;
        }
        // 击发前最近一帧丢帧会把 previousIndices_ 清空，此时沿用最近一次有效画面。
        const bool noPrevious = previousIndices_[0] < 0 && previousIndices_[1] < 0;
        pendingShot_ = PendingShot{
            .targetIndex = *selectedIndex_,
            .firedAt = now,
            .lastSeenAt = now,
            .visibleAtFire = noPrevious ? lastValidIndices_ : previousIndices_};
    }

    void markFired()
    {
        markFired(lastUpdateAt_);
    }

    // 关闭后退回纯开环：相位只按角速度累加，每帧直接以观测角度覆盖，不做滤波。
    void setUseKalman(bool enabled)
    {
        if (useKalman_ == enabled)
            return;
        useKalman_ = enabled;
        if (enabled && initialized_)
            phaseFilter_.init(phaseFilter_.phase);
    }

    void setRecordHitTargets(bool enabled)
    {
        recordHitTargets_ = enabled;
        if (!enabled)
            reset();
    }

    void reset()
    {
        resetRoundState();
        lastFiredIndex_.reset();
        lastValidIndices_ = {-1, -1};
        singleTargetDebouncer_.reset(false);
        singleStable_ = false;
        singleRaw_ = false;
        singleStartedAt_ = 0;
        lastShotAt_ = std::numeric_limits<int>::min();
    }

    std::vector<TargetMarker> markers(double radius) const
    {
        std::vector<TargetMarker> result;
        if (!initialized_)
            return result;

        result.reserve(targets_.size());
        for (std::size_t i = 0; i < targets_.size(); ++i)
        {
            const auto& target = targets_[i];
            const frc::Translation2d offset{
                units::meter_t{radius * target.rotation.Cos()},
                units::meter_t{radius * target.rotation.Sin()}};
            result.push_back({ToXYZ(offset, center_), target.active,
                              lastFiredIndex_ == i});
        }
        return result;
    }

    // 把观测到的目标换成滤波后相位对应的点；角速度估计仍应使用原始观测，避免反馈。
    frc::Translation3d smoothed(const frc::Translation3d& observed) const
    {
        if (!initialized_)
            return observed;
        const auto index = match(observed);
        if (!index)
            return observed;

        const auto& rotation = targets_[*index].rotation;
        const frc::Translation2d offset{
            units::meter_t{kTRAJECTORY_RADIUS * rotation.Cos()},
            units::meter_t{kTRAJECTORY_RADIUS * rotation.Sin()}};
        const auto point = ToXYZ(offset, center_);
        return frc::Translation3d{observed.X(), point.Y(), point.Z()};
    }

    // 观测点当前对应的靶槽位，匹配不上返回 -1。
    int slotOf(const frc::Translation3d& observed) const
    {
        if (!initialized_)
            return -1;
        const auto index = match(observed);
        return index ? static_cast<int>(*index) : -1;
    }

    bool initialized() const
    {
        return initialized_;
    }

    // 调试用：最近一次相位修正的量测、滤波结果、新息、增益和角速度修正，角度单位为度。
    struct FilterDebug
    {
        double measuredPhaseDeg = 0.0;
        double filteredPhaseDeg = 0.0;
        double innovationDeg = 0.0;
        double gain = 0.0;
        double rateError = 0.0;
        double phaseStdDeg = 0.0;
    };

    FilterDebug filterDebug() const
    {
        constexpr double kRadToDeg = 180.0 / std::numbers::pi;
        return {
            .measuredPhaseDeg = filterDebug_.measuredPhase * kRadToDeg,
            .filteredPhaseDeg = phaseFilter_.phase * kRadToDeg,
            .innovationDeg = phaseFilter_.lastInnovation * kRadToDeg,
            .gain = phaseFilter_.lastGain,
            .rateError = phaseFilter_.rateError,
            .phaseStdDeg = std::sqrt(std::max(phaseFilter_.p00, 0.0)) * kRadToDeg};
    }

private:
    // 五个槽位公共相位（槽位 0）的两状态卡尔曼滤波：[相位, 相对输入角速度的修正]。
    struct PhaseFilter
    {
        double phase = 0.0;
        double rateError = 0.0;
        double p00 = 1.0;
        double p01 = 0.0;
        double p11 = 1.0;
        double lastInnovation = 0.0;
        double lastGain = 0.0;

        static double wrap(double angle)
        {
            return std::remainder(angle, 2.0 * std::numbers::pi);
        }

        void init(double initialPhase)
        {
            const double sigma = kPHASE_MEASURE_STD_DEG * std::numbers::pi / 180.0;
            phase = wrap(initialPhase);
            rateError = 0.0;
            p00 = sigma * sigma;
            p01 = 0.0;
            p11 = 0.3 * 0.3;
        }

        void predict(double dt, double inputDelta)
        {
            phase = wrap(phase + inputDelta + rateError * dt);
            const double n00 = p00 + 2.0 * dt * p01 + dt * dt * p11 +
                kRATE_PROCESS_NOISE * dt * dt * dt / 3.0 + kPHASE_PROCESS_NOISE * dt;
            const double n01 = p01 + dt * p11 + kRATE_PROCESS_NOISE * dt * dt / 2.0;
            const double n11 = p11 + kRATE_PROCESS_NOISE * dt;
            p00 = n00;
            p01 = n01;
            p11 = n11;
        }

        void correct(double measuredPhase)
        {
            const double sigma = kPHASE_MEASURE_STD_DEG * std::numbers::pi / 180.0;
            const double innovation = wrap(measuredPhase - phase);
            const double s = p00 + sigma * sigma;
            const double k0 = p00 / s;
            const double k1 = p01 / s;
            lastInnovation = innovation;
            lastGain = k0;
            phase = wrap(phase + k0 * innovation);
            rateError += k1 * innovation;
            const double n00 = (1.0 - k0) * p00;
            const double n01 = (1.0 - k0) * p01;
            const double n11 = p11 - k1 * p01;
            p00 = n00;
            p01 = n01;
            p11 = n11;
        }
    };
    struct Target
    {
        frc::Rotation2d rotation;
        bool active = false;
    };

    struct PendingShot
    {
        std::size_t targetIndex;
        int firedAt;
        int lastSeenAt;
        std::array<int, 2> visibleAtFire;
    };

    void resetRoundState()
    {
        for (auto& target : targets_)
            target.active = false;
        selectedIndex_.reset();
        pendingShot_.reset();
        shotTarget_.reset();
        shotCount_ = 0;
        previousIndices_ = {-1, -1};
    }

    std::optional<std::array<int, 2>> matchPositions(
        const std::vector<frc::Translation3d>& positions) const
    {
        std::array<int, 2> indices{-1, -1};
        for (std::size_t i = 0; i < positions.size(); ++i)
        {
            const auto matchResult = match(positions[i]);
            if (!matchResult)
                return std::nullopt;
            indices[i] = static_cast<int>(*matchResult);
        }
        if (indices[0] >= 0 && indices[0] == indices[1])
            return std::nullopt;
        return indices;
    }

    int chooseInactiveTarget(const std::array<int, 2>& indices) const
    {
        // 两个都未激活时记录可能丢了，刚击发过的那个更可能是已命中的。
        if (shotTarget_)
        {
            for (int index : indices)
            {
                if (index >= 0 && !targets_[index].active &&
                    static_cast<std::size_t>(index) != *shotTarget_)
                {
                    return index;
                }
            }
        }
        for (int index : indices)
        {
            if (index >= 0 && !targets_[index].active &&
                !containsIndex(previousIndices_, index))
            {
                return index;
            }
        }
        if (selectedIndex_ && containsIndex(indices,
                                            static_cast<int>(*selectedIndex_)) &&
            !targets_[*selectedIndex_].active)
        {
            return static_cast<int>(*selectedIndex_);
        }
        for (int index : indices)
        {
            if (index >= 0 && !targets_[index].active)
                return index;
        }
        return -1;
    }

    int findRefreshedInactive(const std::array<int, 2>& observed,
                              const std::array<int, 2>& visibleAtFire) const
    {
        for (int index : observed)
        {
            if (index < 0 || targets_[index].active ||
                containsIndex(visibleAtFire, index))
            {
                continue;
            }
            return index;
        }
        return -1;
    }

    static bool containsIndex(const std::array<int, 2>& indices, int index)
    {
        return indices[0] == index || indices[1] == index;
    }

    std::optional<frc::Translation3d> positionForIndex(
        const std::array<int, 2>& indices,
        const std::vector<frc::Translation3d>& positions,
        int index) const
    {
        for (std::size_t i = 0; i < positions.size(); ++i)
        {
            if (indices[i] == index)
                return positions[i];
        }
        return std::nullopt;
    }

    bool allActive() const
    {
        return std::all_of(targets_.begin(), targets_.end(),
            [](const Target& target) { return target.active; });
    }

    std::optional<frc::Rotation2d> posToAngle(
        const frc::Translation3d& position) const
    {
        return ToYZ(position, center_).Angle();
    }

    void advanceRotations(int now, double omega)
    {
        if (!initialized_ || now <= lastUpdateAt_ || !std::isfinite(omega))
        {
            lastUpdateAt_ = std::max(lastUpdateAt_, now);
            return;
        }

        const double dt = (now - lastUpdateAt_) / 1000.0;
        const double inputDelta = (anti_ ? 1 : -1) * omega * dt;
        if (useKalman_)
            phaseFilter_.predict(dt, inputDelta);
        else
            phaseFilter_.phase = PhaseFilter::wrap(phaseFilter_.phase + inputDelta);
        applyPhaseToSlots();
        lastUpdateAt_ = now;
    }

    void applyPhaseToSlots()
    {
        constexpr double kSlotAngle = 2.0 * std::numbers::pi / 5.0;
        for (std::size_t i = 0; i < targets_.size(); ++i)
        {
            targets_[i].rotation = frc::Rotation2d{units::radian_t{
                phaseFilter_.phase + static_cast<double>(i) * kSlotAngle}};
        }
    }

    bool syncAngles(const std::vector<frc::Translation3d>& positions)
    {
        std::optional<std::size_t> anchorIndex;
        const frc::Translation3d* anchorPosition = nullptr;
        double anchorDelta = std::numeric_limits<double>::max();

        for (const auto& position : positions)
        {
            const auto candidate = match(position);
            if (!candidate)
                continue;
            const auto rotation = posToAngle(position);
            if (!rotation)
                continue;
            const auto index = *candidate;
            const double delta = absRotation(
                *rotation - targets_[index].rotation).Degrees().value();
            if (delta < anchorDelta)
            {
                anchorDelta = delta;
                anchorIndex = index;
                anchorPosition = &position;
            }
        }

        if (!anchorIndex)
            return false;
        const auto rotation = posToAngle(*anchorPosition);
        if (!rotation)
            return false;

        constexpr double kSlotAngle = 2.0 * std::numbers::pi / 5.0;
        const double measuredPhase = rotation->Radians().value() -
            static_cast<double>(*anchorIndex) * kSlotAngle;
        if (useKalman_)
        {
            phaseFilter_.correct(measuredPhase);
        }
        else
        {
            const double wrapped = PhaseFilter::wrap(measuredPhase);
            phaseFilter_.lastInnovation = PhaseFilter::wrap(wrapped - phaseFilter_.phase);
            phaseFilter_.lastGain = 1.0;
            phaseFilter_.phase = wrapped;
        }
        filterDebug_.measuredPhase = PhaseFilter::wrap(measuredPhase);
        applyPhaseToSlots();
        return true;
    }

    std::optional<std::size_t> match(
        const frc::Translation3d& position) const
    {
        const auto rotation = posToAngle(position);
        if (!rotation)
            return std::nullopt;

        std::optional<std::size_t> bestMatch;
        double minDelta = std::numeric_limits<double>::max();
        for (std::size_t i = 0; i < targets_.size(); ++i)
        {
            const double delta = absRotation(
                *rotation - targets_[i].rotation).Degrees().value();
            if (delta <= kTARGET_MATCH_TOLERANCE.value() && delta < minDelta)
            {
                minDelta = delta;
                bestMatch = i;
            }
        }
        return bestMatch;
    }

    struct MeasureDebug
    {
        double measuredPhase = 0.0;
    };

    std::array<Target, 5> targets_;
    PhaseFilter phaseFilter_;
    MeasureDebug filterDebug_;
    frc::Translation3d center_;
    int lastUpdateAt_ = 0;
    bool initialized_ = false;
    bool recordHitTargets_ = true;
    bool useKalman_ = true;
    bool anti_ = false;
    Debouncer singleTargetDebouncer_{
        kSINGLE_TARGET_RESET_FRAMES, DebounceEdge::Rising};
    bool singleStable_ = false;
    bool singleRaw_ = false;
    int singleStartedAt_ = 0; // 当前这段连续单目标的起点
    int lastShotAt_ = std::numeric_limits<int>::min();
    std::optional<std::size_t> selectedIndex_;
    std::optional<std::size_t> lastFiredIndex_;
    std::optional<PendingShot> pendingShot_;
    std::optional<std::size_t> shotTarget_;
    int shotCount_ = 0;
    bool canFire_ = false;
    std::array<int, 2> previousIndices_{-1, -1};
    std::array<int, 2> lastValidIndices_{-1, -1};
};

#endif // TARGET_MATCHER_SWITCH_H
