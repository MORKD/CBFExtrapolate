#pragma once
#include <Geode/Geode.hpp>
#include <algorithm>
#include <cmath>

#ifdef GEODE_IS_IOS
#include <QuartzCore/CABase.h>
#endif

using namespace geode::prelude;

namespace math_ceiling {

inline double getDisplayAlignedTimestamp(double baseTimestampSec) {
#ifdef GEODE_IS_IOS
  static double s_lastMediaTime = 0.0;
  static double s_emaPeriod = 1.0 / 60.0;

  double mediaNow = CACurrentMediaTime();
  if (s_lastMediaTime > 0.0) {
    double measuredDt = mediaNow - s_lastMediaTime;
    if (measuredDt > 0.002 && measuredDt < 0.05) {
      s_emaPeriod = s_emaPeriod * 0.90 + measuredDt * 0.10;
    }
  }
  s_lastMediaTime = mediaNow;

  double targetInterval =
      static_cast<double>(CCDirector::sharedDirector()->getAnimationInterval());
  double framePeriod = (targetInterval > 0.002 && targetInterval < 0.05)
                           ? (s_emaPeriod * 0.7 + targetInterval * 0.3)
                           : s_emaPeriod;

  double phase = std::fmod(mediaNow, framePeriod);
  double timeToNextScanout = framePeriod - phase;
  double compensation =
      std::clamp(timeToNextScanout * 0.5, 0.0, framePeriod * 0.5);
  return baseTimestampSec + compensation;
#else
  return baseTimestampSec;
#endif
}

inline float shortestAngleDelta(float fromDeg, float toDeg) {
  return std::fmod(toDeg - fromDeg + 540.f, 360.f) - 180.f;
}

inline float evalCubicHermiteAngle(float p0, float p1, float v0DegPerSec,
                                   float v1DegPerSec, float t, float spanSec) {
  t = std::clamp(t, 0.f, 1.f);
  float t2 = t * t;
  float t3 = t2 * t;
  float dTheta = shortestAngleDelta(p0, p1);
  float m0 = v0DegPerSec * spanSec;
  float m1 = v1DegPerSec * spanSec;

  float h10 = t3 - 2.f * t2 + t;
  float h01 = -2.f * t3 + 3.f * t2;
  float h11 = t3 - t2;

  return p0 + (h01 * dTheta) + (h10 * m0) + (h11 * m1);
}

inline CCPoint evalQuinticHermite2D(CCPoint p0, CCPoint v0, CCPoint a0,
                                    CCPoint p1, CCPoint v1, CCPoint a1,
                                    float t, float T) {
  t = std::clamp(t, 0.f, 1.f);
  if (T <= 1e-6f)
    return p1;

  float t2 = t * t;
  float t3 = t2 * t;
  float t4 = t3 * t;
  float t5 = t4 * t;
  float T2 = T * T;

  float H0 = 1.f - 10.f * t3 + 15.f * t4 - 6.f * t5;
  float H1 = T * (t - 6.f * t3 + 8.f * t4 - 3.f * t5);
  float H2 = 0.5f * T2 * (t2 - 3.f * t3 + 3.f * t4 - t5);
  float H3 = 10.f * t3 - 15.f * t4 + 6.f * t5;
  float H4 = T * (-4.f * t3 + 7.f * t4 - 3.f * t5);
  float H5 = 0.5f * T2 * (t3 - 2.f * t4 + t5);

  return CCPoint(
      H0 * p0.x + H1 * v0.x + H2 * a0.x + H3 * p1.x + H4 * v1.x + H5 * a1.x,
      H0 * p0.y + H1 * v0.y + H2 * a0.y + H3 * p1.y + H4 * v1.y + H5 * a1.y);
}

struct HybridQuinticSpring2D {
  CCPoint offset = CCPoint(0.f, 0.f);
  CCPoint velocity = CCPoint(0.f, 0.f);
  CCPoint prevVel = CCPoint(0.f, 0.f);
  CCPoint lastRenderedPos = CCPoint(0.f, 0.f);
  double lastRenderTimestamp = 0.0;
  double bridgeStartTime = 0.0;
  CCPoint bridgeP0 = CCPoint(0.f, 0.f);
  CCPoint bridgeV0 = CCPoint(0.f, 0.f);
  CCPoint bridgeA0 = CCPoint(0.f, 0.f);
  bool bridging = false;
  bool initialized = false;

  void reset() {
    offset = CCPoint(0.f, 0.f);
    velocity = CCPoint(0.f, 0.f);
    prevVel = CCPoint(0.f, 0.f);
    lastRenderedPos = CCPoint(0.f, 0.f);
    lastRenderTimestamp = 0.0;
    bridgeStartTime = 0.0;
    bridging = false;
    initialized = false;
  }

  CCPoint filter(CCPoint targetPos, CCPoint targetVel, double nowSec,
                 float halfLifeSec) {
    if (!initialized) {
      lastRenderedPos = targetPos;
      prevVel = targetVel;
      lastRenderTimestamp = nowSec;
      initialized = true;
      return targetPos;
    }

    float dt = (float)(std::clamp(nowSec - lastRenderTimestamp, 0.0, 0.05));
    lastRenderTimestamp = nowSec;

    CCPoint frameJump = targetPos - (lastRenderedPos - offset);
    if (frameJump.getLengthSq() > 2025.f) {
      offset = CCPoint(0.f, 0.f);
      velocity = CCPoint(0.f, 0.f);
      prevVel = targetVel;
      lastRenderedPos = targetPos;
      bridging = false;
      return targetPos;
    }

    CCPoint residual = lastRenderedPos - targetPos;
    float resSq = residual.getLengthSq();

    if (resSq > 0.0025f && !bridging && dt > 1e-6f) {
      bridgeStartTime = nowSec - (double)dt;
      bridgeP0 = lastRenderedPos;
      bridgeV0 = prevVel;
      bridgeA0 = (targetVel - prevVel) * (1.f / dt);
      bridging = true;
    }

    float bridgeSpan = std::max(halfLifeSec * 1.35f, 0.0006f);
    if (bridging) {
      float elapsed = (float)(nowSec - bridgeStartTime);
      if (elapsed < bridgeSpan && dt > 1e-6f) {
        float u = elapsed / bridgeSpan;
        CCPoint targetAcc = (targetVel - prevVel) * (1.f / dt);
        CCPoint bridged =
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
    }

    if (offset.getLengthSq() > 1e-6f && dt > 0.f) {
      float hl = std::max(halfLifeSec, 0.0004f);
      float omega = 0.69314718f / hl;
      float expTerm = std::exp(-omega * dt);

      CCPoint temp = (velocity + offset * omega) * dt;
      velocity = (velocity - temp * omega) * expTerm;
      offset = (offset + temp) * expTerm;
    } else {
      offset = CCPoint(0.f, 0.f);
      velocity = CCPoint(0.f, 0.f);
    }

    CCPoint smoothed = targetPos + offset;
    lastRenderedPos = smoothed;
    prevVel = targetVel;
    return smoothed;
  }
};

struct CameraQuinticTracker {
  CCPoint prevObjPos = CCPoint(0.f, 0.f);
  CCPoint prevVel = CCPoint(0.f, 0.f);
  CCPoint currVel = CCPoint(0.f, 0.f);
  CCPoint currAcc = CCPoint(0.f, 0.f);
  double lastTickTime = 0.0;
  bool hasHistory = false;

  void reset() {
    prevObjPos = CCPoint(0.f, 0.f);
    prevVel = CCPoint(0.f, 0.f);
    currVel = CCPoint(0.f, 0.f);
    currAcc = CCPoint(0.f, 0.f);
    lastTickTime = 0.0;
    hasHistory = false;
  }

  void recordBaseTick(CCPoint objPos, double nowSec) {
    if (!hasHistory) {
      prevObjPos = objPos;
      lastTickTime = nowSec;
      hasHistory = true;
      return;
    }

    double dt = nowSec - lastTickTime;
    if (dt > 0.0005 && dt < 0.1) {
      float fdt = (float)(dt);
      CCPoint newVel = (objPos - prevObjPos) * (1.f / fdt);
      if ((objPos - prevObjPos).getLengthSq() > 14400.f) {
        currVel = CCPoint(0.f, 0.f);
        currAcc = CCPoint(0.f, 0.f);
      } else {
        currAcc = (newVel - prevVel) * (1.f / fdt);
        currVel = newVel;
      }
      prevVel = currVel;
      prevObjPos = objPos;
      lastTickTime = nowSec;
    }
  }
};

} // namespace math_ceiling
