#pragma once
// Opt-in telemetry for offline tuning of the position-spring constants in
// smoothing.hpp (HybridQuinticSpring2D), and a lightweight runtime counter
// for the rotation-unwrap bug fix.
#include <Geode/Geode.hpp>
#include <atomic>
#include <cstdio>
#include <mutex>

using namespace geode::prelude;

namespace telemetry {

struct Sink {
  FILE *file = nullptr;
  std::mutex mtx;
  bool enabled = false;

  std::atomic<uint64_t> rotChecks{0};
  std::atomic<uint64_t> rotAliasHits{0};

  static Sink &get() {
    static Sink s;
    return s;
  }

  void setEnabled(bool v) {
    std::lock_guard<std::mutex> lock(mtx);
    if (v == enabled)
      return;
    enabled = v;
    if (enabled) {
      auto path = Mod::get()->getSaveDir() / "telemetry.csv";
      file = fopen(path.string().c_str(), "a");
      if (file) {
        fseek(file, 0, SEEK_END);
        if (ftell(file) == 0) {
          fputs("tSec,player,dtSec,framePeriod,targetX,targetY,targetVelX,"
                "targetVelY,lookVelX,lookVelY,nearSolidBoundary,"
                "userBiasMs\n",
                file);
        }
      }
    } else if (file) {
      fclose(file);
      file = nullptr;
    }
  }

  void logPositionSample(double tSec, int player, double dtSec,
                         double framePeriod, double targetX, double targetY,
                         double targetVelX, double targetVelY,
                         double lookVelX, double lookVelY,
                         bool nearSolidBoundary, double userBiasMs) {
    std::lock_guard<std::mutex> lock(mtx);
    if (!enabled || !file)
      return;
    static uint64_t rowCount = 0;
    fprintf(file,
           "%.6f,%d,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%d,%.6f\n",
           tSec, player, dtSec, framePeriod, targetX, targetY, targetVelX,
           targetVelY, lookVelX, lookVelY, nearSolidBoundary ? 1 : 0,
           userBiasMs);
    if ((++rowCount & 0x3F) == 0)
      fflush(file);
  }

  void noteRotationAliasCheck(bool aliasSuspect) {
    uint64_t checks = rotChecks.fetch_add(1, std::memory_order_relaxed) + 1;
    if (aliasSuspect)
      rotAliasHits.fetch_add(1, std::memory_order_relaxed);
    if (checks % 1800 == 0) {
      uint64_t hits = rotAliasHits.load(std::memory_order_relaxed);
      if (hits > 0) {
        geode::log::info(
            "[CBFExtrapolate] rotation unwrap has corrected {}/{} ticks "
            "({:.3f}%) since load -- these would have aliased under the "
            "old wrapped-delta logic.",
            hits, checks, 100.0 * static_cast<double>(hits) /
                              static_cast<double>(checks));
      }
    }
  }
};

inline bool enabled() { return Sink::get().enabled; }

} // namespace telemetry
