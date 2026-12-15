#pragma once
#include "telemetry.hpp"
#include <Geode/Geode.hpp>
#include <algorithm>
#include <cmath>

#ifdef GEODE_IS_IOS
#include <QuartzCore/CABase.h>

// Implemented in displaylink.mm (Objective-C++ -- CADisplayLink has no C
// API). Only actually linked in if CMakeLists.txt globs *.mm for the iOS
// target; if that change hasn't been made, these symbols don't exist and
// this file won't link, by design rather than by a silent no-op, since a
// missing link error is the honest signal that the build-system half of
// this change is still outstanding.
extern "C" void cbfDisplayLinkStart();
extern "C" void cbfDisplayLinkGetState(double *outTargetTimestamp,
                                       double *outDuration,
                                       double *outJitterEma, bool *outStarted);
#endif

using namespace geode::prelude;

namespace math_ceiling {

struct Vec2d {
  double x = 0.0;
  double y = 0.0;

  constexpr Vec2d() = default;
  constexpr Vec2d(double x_, double y_) : x(x_), y(y_) {}
  explicit Vec2d(const CCPoint &p)
      : x(static_cast<double>(p.x)), y(static_cast<double>(p.y)) {}

  constexpr Vec2d operator+(const Vec2d &o) const { return {x + o.x, y + o.y}; }
  constexpr Vec2d operator-(const Vec2d &o) const { return {x - o.x, y - o.y}; }
  constexpr Vec2d operator*(double s) const { return {x * s, y * s}; }
  constexpr double lengthSq() const { return x * x + y * y; }
  double length() const { return std::sqrt(lengthSq()); }
  CCPoint toCCPoint() const {
    return CCPoint(static_cast<float>(x), static_cast<float>(y));
  }
};

struct DisplayTiming {
  double alignedTimestamp = 0.0;
  double framePeriod = 1.0 / 60.0;
};

inline DisplayTiming getDisplayAlignedTiming(double baseTimestampSec) {
#ifdef GEODE_IS_IOS
  static bool s_linkStarted = false;
  if (!s_linkStarted) {
    cbfDisplayLinkStart();
    s_linkStarted = true;
  }

  double targetTimestamp = 0.0, duration = 1.0 / 60.0, jitterEma = 0.0;
  bool started = false;
  cbfDisplayLinkGetState(&targetTimestamp, &duration, &jitterEma, &started);

  double mediaNow = CACurrentMediaTime();

  // Old EMA-polling approximation, kept as the fallback for the real
  // (short) window right after launch where the display link has been
  // created but hasn't fired its first callback yet -- dispatch to the
  // main queue in cbfDisplayLinkStart() is asynchronous, so this window
  // genuinely exists and isn't just defensive paranoia.
  if (!started || targetTimestamp <= 0.0 || duration <= 0.002 ||
      duration >= 0.05) {
    static double s_lastMediaTime = 0.0;
    static double s_emaPeriod = 1.0 / 60.0;
    if (s_lastMediaTime > 0.0) {
      double measuredDt = mediaNow - s_lastMediaTime;
      if (measuredDt > 0.002 && measuredDt < 0.05) {
        s_emaPeriod = s_emaPeriod * 0.90 + measuredDt * 0.10;
      }
    }
    s_lastMediaTime = mediaNow;
    double phase = std::fmod(mediaNow, s_emaPeriod);
    if (phase < 0.0)
      phase += s_emaPeriod;
    double compensation =
        std::clamp((s_emaPeriod - phase) * 0.50, 0.0, s_emaPeriod * 0.50);
    return {baseTimestampSec + compensation, s_emaPeriod};
  }

  // Steady state: targetTimestamp is the exact hardware compositor
  // deadline the in-flight frame is being composited for, so "lead" is
  // just how far ahead of now that deadline sits (clamped so a stale
  // targetTimestamp can't go negative or exceed one frame).
  double lead = std::clamp(targetTimestamp - mediaNow, 0.0, duration);

  // Jitter-adaptive attenuation: steady pacing gets the full lead;
  // jittery pacing (a dropped frame, a ProMotion refresh-rate drop, a
  // thermal stutter) pulls the lead factor back toward 0.5 so prediction
  // doesn't overshoot into the stutter. jitterEma is normalized against
  // duration so the same attenuation curve is meaningful at 60Hz, 120Hz,
  // or an adaptive-sync refresh rate.
  double jitterRatio = std::clamp(jitterEma / duration, 0.0, 1.0);
  double leadFactor = 1.0 - jitterRatio * 0.5;
  double compensation = lead * leadFactor;

  return {baseTimestampSec + compensation, duration};
#else
  double targetInterval =
      static_cast<double>(CCDirector::sharedDirector()->getAnimationInterval());
  double framePeriod = (targetInterval > 0.002 && targetInterval < 0.05)
                           ? targetInterval
                           : (1.0 / 60.0);
  return {baseTimestampSec, framePeriod};
#endif
}

inline double shortestAngleDelta(double fromDeg, double toDeg) {
  double diff = std::fmod(toDeg - fromDeg + 540.0, 360.0);
  if (diff < 0.0)
    diff += 360.0;
  return diff - 180.0;
}

inline double unwrapAngleDelta(double fromDeg, double toDeg,
                               double prevVelDegPerSec, double dtSec) {
  double wrapped = shortestAngleDelta(fromDeg, toDeg);
  if (dtSec <= 1e-7 || prevVelDegPerSec == 0.0)
    return wrapped;

  double expected = prevVelDegPerSec * dtSec;
  double best = wrapped;
  double bestErr = std::abs(wrapped - expected);
  for (double k : {-360.0, 360.0}) {
    double candidate = wrapped + k;
    double err = std::abs(candidate - expected);
    if (err < bestErr) {
      bestErr = err;
      best = candidate;
    }
  }
  return best;
}

inline double fritschCarlsonClamp(double m, double delta) {
  if (delta == 0.0)
    return 0.0;
  if ((m > 0.0 && delta < 0.0) || (m < 0.0 && delta > 0.0))
    return 0.0;
  double bound = 3.0 * std::abs(delta);
  return std::clamp(m, -bound, bound);
}

inline double evalCubicHermiteAngle(double p0, double p1, double m0, double m1,
                                    double t, double spanSec) {
  if (spanSec <= 1e-7)
    return p1;
  t = std::clamp(t, 0.0, 1.0);
  double delta = p1 - p0;
  m0 = fritschCarlsonClamp(m0, delta);
  m1 = fritschCarlsonClamp(m1, delta);

  double t2 = t * t;
  double t3 = t2 * t;
  double h10 = t3 - 2.0 * t2 + t;
  double h01 = -2.0 * t3 + 3.0 * t2;
  double h11 = t3 - t2;

  return p0 + (h01 * delta) + (h10 * m0) + (h11 * m1);
}

inline Vec2d evalQuinticHermite2D(Vec2d p0, Vec2d v0, Vec2d a0, Vec2d p1,
                                  Vec2d v1, Vec2d a1, double t, double T) {
  t = std::clamp(t, 0.0, 1.0);
  if (T <= 1e-9)
    return p1;

  double t2 = t * t;
  double t3 = t2 * t;
  double t4 = t3 * t;
  double t5 = t4 * t;
  double T2 = T * T;

  double H0 = 1.0 - 10.0 * t3 + 15.0 * t4 - 6.0 * t5;
  double H1 = T * (t - 6.0 * t3 + 8.0 * t4 - 3.0 * t5);
  double H2 = 0.5 * T2 * (t2 - 3.0 * t3 + 3.0 * t4 - t5);
  double H3 = 10.0 * t3 - 15.0 * t4 + 6.0 * t5;
  double H4 = T * (-4.0 * t3 + 7.0 * t4 - 3.0 * t5);
  double H5 = 0.5 * T2 * (t3 - 2.0 * t4 + t5);

  return {
      H0 * p0.x + H1 * v0.x + H2 * a0.x + H3 * p1.x + H4 * v1.x + H5 * a1.x,
      H0 * p0.y + H1 * v0.y + H2 * a0.y + H3 * p1.y + H4 * v1.y + H5 * a1.y};
}

inline double computeOptimalHalfLife(double errorLen, double velDeltaLen,
                                     double framePeriodSec, double userBiasMs,
                                     bool nearSolidBoundary) {
  if (nearSolidBoundary)
    return 0.00035;

  double posShock = std::clamp(errorLen / 6.0, 0.0, 1.0);
  double velShock = std::clamp(velDeltaLen / 900.0, 0.0, 1.0);
  double shock = std::max(posShock, velShock);
  double smoothShock = shock * shock * (3.0 - 2.0 * shock);

  double minHl = 0.00035;
  double maxHl = std::clamp(framePeriodSec * 0.22, 0.0012, 0.0045);

  double biasScale = std::clamp(userBiasMs / 1.2, 0.35, 2.5);
  double autoHl = (minHl + (maxHl - minHl) * smoothShock) * biasScale;

  return std::clamp(autoHl, 0.00035, 0.0080);
}

struct HybridQuinticSpring2D {
  Vec2d offset{};
  Vec2d velocity{};
  Vec2d prevVel{};
  Vec2d lastRenderedPos{};
  double lastRenderTimestamp = 0.0;
  double bridgeStartTime = 0.0;
  Vec2d bridgeP0{};
  Vec2d bridgeV0{};
  Vec2d bridgeA0{};
  bool bridging = false;
  bool initialized = false;

  double ewmaVarX = 4.0;
  double ewmaVarY = 4.0;
  bool lastNearSolidBoundary = false;

  static constexpr double kCritDampedK = 1.67834699;
  static constexpr double kGateDecay = 0.95;
  static constexpr double kMahalanobisThreshold = 9.21034;
  static constexpr double kMinVar = 0.25;

  void reset() {
    offset = {};
    velocity = {};
    prevVel = {};
    lastRenderedPos = {};
    lastRenderTimestamp = 0.0;
    bridgeStartTime = 0.0;
    bridging = false;
    initialized = false;
    ewmaVarX = 4.0;
    ewmaVarY = 4.0;
    lastNearSolidBoundary = false;
  }

  Vec2d filter(Vec2d targetPos, Vec2d targetVel, Vec2d lookaheadVel,
               double nowSec, double framePeriodSec, double userBiasMs,
               bool nearSolidBoundary, int telemetryPlayerIndex = -1,
               double timeScale = 1.0) {
    if (!initialized) {
      lastRenderedPos = targetPos;
      prevVel = targetVel;
      lastRenderTimestamp = nowSec;
      double baseVar = std::max(
          4.0, targetVel.lengthSq() * framePeriodSec * framePeriodSec * 0.25);
      ewmaVarX = baseVar;
      ewmaVarY = baseVar;
      initialized = true;
      return targetPos;
    }

    double dt = std::clamp(nowSec - lastRenderTimestamp, 0.0, 0.05);
    lastRenderTimestamp = nowSec;

    if (telemetry::enabled() && telemetryPlayerIndex >= 0) {
      telemetry::Sink::get().logPositionSample(
          nowSec, telemetryPlayerIndex, dt, framePeriodSec, targetPos.x,
          targetPos.y, targetVel.x, targetVel.y, lookaheadVel.x,
          lookaheadVel.y, nearSolidBoundary, userBiasMs);
    }

    double effectiveRate = 240.0 * std::max(timeScale, 0.05);
    Vec2d targetAcc = (lookaheadVel - targetVel) * effectiveRate;
    Vec2d predictedPos =
        lastRenderedPos + prevVel * dt + targetAcc * (0.5 * dt * dt);

    Vec2d predictionError = predictedPos - targetPos;
    double errSq = predictionError.lengthSq();
    double mahalSq = (predictionError.x * predictionError.x) / ewmaVarX +
                     (predictionError.y * predictionError.y) / ewmaVarY;

    double oneFrameTravelSq =
        targetVel.lengthSq() * framePeriodSec * framePeriodSec;
    constexpr double kTeleportMarginSq = 9.0;
    constexpr double kHardResetFloorSq = 2025.0;
    double hardResetThresholdSq =
        std::max(kHardResetFloorSq, oneFrameTravelSq * kTeleportMarginSq);

    if ((mahalSq > kMahalanobisThreshold && errSq > 16.0) ||
        errSq > hardResetThresholdSq) {
      offset = {};
      velocity = {};
      prevVel = targetVel;
      lastRenderedPos = targetPos;
      bridging = false;
      double resetVar = std::max(
          4.0, targetVel.lengthSq() * framePeriodSec * framePeriodSec * 0.25);
      ewmaVarX = resetVar;
      ewmaVarY = resetVar;
      return targetPos;
    }

    ewmaVarX = std::max(kMinVar, ewmaVarX * kGateDecay +
                                     predictionError.x * predictionError.x *
                                         (1.0 - kGateDecay));
    ewmaVarY = std::max(kMinVar, ewmaVarY * kGateDecay +
                                     predictionError.y * predictionError.y *
                                         (1.0 - kGateDecay));

    if (nearSolidBoundary && !lastNearSolidBoundary) {
      velocity.y = 0.0;
    }
    lastNearSolidBoundary = nearSolidBoundary;

    double halfLifeSec = computeOptimalHalfLife(
        std::sqrt(errSq), (targetVel - prevVel).length(), framePeriodSec,
        userBiasMs, nearSolidBoundary);

    double halfLifeX = computeOptimalHalfLife(
        std::abs(predictionError.x), std::abs(targetVel.x - prevVel.x),
        framePeriodSec, userBiasMs, nearSolidBoundary);
    double halfLifeY = computeOptimalHalfLife(
        std::abs(predictionError.y), std::abs(targetVel.y - prevVel.y),
        framePeriodSec, userBiasMs, nearSolidBoundary);

    if (errSq > 0.0025 && !bridging && dt > 1e-7 && !nearSolidBoundary) {
      bridgeStartTime = nowSec - dt;
      bridgeP0 = lastRenderedPos;
      bridgeV0 = prevVel;
      bridgeA0 = (targetVel - prevVel) * (1.0 / dt);
      bridging = true;
    }

    double bridgeSpan = std::max(halfLifeSec * 1.35, 0.0005);
    if (bridging && !nearSolidBoundary) {
      double elapsed = nowSec - bridgeStartTime;
      if (elapsed < bridgeSpan && dt > 1e-7) {
        double u = elapsed / bridgeSpan;
        Vec2d bridged =
            evalQuinticHermite2D(bridgeP0, bridgeV0, bridgeA0, targetPos,
                                 targetVel, targetAcc, u, bridgeSpan);
        offset = bridged - targetPos;
        lastRenderedPos = bridged;
        prevVel = targetVel;
        return bridged;
      } else {
        bridging = false;
        offset = lastRenderedPos - targetPos;
      }
    } else if (nearSolidBoundary) {
      bridging = false;
    }

    if (offset.lengthSq() > 1e-12 && dt > 0.0) {
      double hlX = std::max(halfLifeX, 0.00035);
      double hlY = std::max(halfLifeY, 0.00035);
      double omegaX = kCritDampedK / hlX;
      double omegaY = kCritDampedK / hlY;
      double expX = std::exp(-omegaX * dt);
      double expY = std::exp(-omegaY * dt);

      double tempX = (velocity.x + offset.x * omegaX) * dt;
      double tempY = (velocity.y + offset.y * omegaY) * dt;
      velocity.x = (velocity.x - tempX * omegaX) * expX;
      velocity.y = (velocity.y - tempY * omegaY) * expY;
      offset.x = (offset.x + tempX) * expX;
      offset.y = (offset.y + tempY) * expY;
    } else {
      offset = {};
      velocity = {};
    }

    Vec2d smoothed = targetPos + offset;
    lastRenderedPos = smoothed;
    prevVel = targetVel;
    return smoothed;
  }
};

struct CameraQuinticTracker {
  Vec2d prevObjPos{};
  Vec2d prevVel{};
  Vec2d currVel{};
  Vec2d currAcc{};
  double lastTickTime = 0.0;
  bool hasHistory = false;

  void reset() {
    prevObjPos = {};
    prevVel = {};
    currVel = {};
    currAcc = {};
    lastTickTime = 0.0;
    hasHistory = false;
  }

  void recordBaseTick(CCPoint objPosCC, double nowSec) {
    Vec2d objPos(objPosCC);
    if (!hasHistory) {
      prevObjPos = objPos;
      lastTickTime = nowSec;
      hasHistory = true;
      return;
    }
    double dt = nowSec - lastTickTime;
    if (dt > 0.0005 && dt < 0.1) {
      Vec2d newVel = (objPos - prevObjPos) * (1.0 / dt);
      if ((objPos - prevObjPos).lengthSq() > 14400.0) {
        currVel = {};
        currAcc = {};
      } else {
        currAcc = (newVel - prevVel) * (1.0 / dt);
        currVel = newVel;
      }
      prevVel = currVel;
      prevObjPos = objPos;
      lastTickTime = nowSec;
    }
  }
};

} // namespace math_ceiling
