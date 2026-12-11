#pragma once
#include <Geode/Geode.hpp>
#include <algorithm>
#include <cmath>

using namespace geode::prelude;

namespace math_ceiling {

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

struct CriticallyDampedSpring2D {
  CCPoint offset = CCPoint(0.f, 0.f);
  CCPoint velocity = CCPoint(0.f, 0.f);
  CCPoint lastRenderedPos = CCPoint(0.f, 0.f);
  double lastRenderTimestamp = 0.0;
  bool initialized = false;

  void reset() {
    offset = CCPoint(0.f, 0.f);
    velocity = CCPoint(0.f, 0.f);
    lastRenderedPos = CCPoint(0.f, 0.f);
    lastRenderTimestamp = 0.0;
    initialized = false;
  }

  CCPoint filter(CCPoint targetPos, double nowSec, float halfLifeSec) {
    if (!initialized) {
      lastRenderedPos = targetPos;
      lastRenderTimestamp = nowSec;
      initialized = true;
      return targetPos;
    }

    float dt =
        static_cast<float>(std::clamp(nowSec - lastRenderTimestamp, 0.0, 0.05));
    lastRenderTimestamp = nowSec;

    CCPoint frameJump = targetPos - (lastRenderedPos - offset);
    if (frameJump.getLengthSq() > 2025.f) {
      offset = CCPoint(0.f, 0.f);
      velocity = CCPoint(0.f, 0.f);
      lastRenderedPos = targetPos;
      return targetPos;
    }

    CCPoint residual = lastRenderedPos - targetPos;
    if (residual.getLengthSq() > 0.0025f) {
      offset = residual;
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
      float fdt = static_cast<float>(dt);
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
