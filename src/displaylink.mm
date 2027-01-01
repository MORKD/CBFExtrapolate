// CADisplayLink has no C API -- it is strictly Objective-C (target/selector
// callback only; Apple never added a block-based initializer for it), so
// this one file is compiled as Objective-C++ and bridges real hardware
// vsync timestamps out to the rest of the mod (plain C++) through a small
// extern "C" interface. This file is only useful if CMakeLists.txt globs
// *.mm sources for the iOS target -- see the note sent alongside this file;
// without that change this file is simply never compiled, and smoothing.hpp
// falls back to its previous EMA-polling approximation automatically.
//
// GEODE_IS_IOS is defined by Geode's own headers (DefaultInclude.hpp,
// pulled in transitively by Geode.hpp), not by the compiler or CMake
// directly. smoothing.hpp includes <Geode/Geode.hpp> before checking this
// macro, so its #ifdef GEODE_IS_IOS block -- and the cbfDisplayLinkStart/
// cbfDisplayLinkGetState calls inside it -- are correctly compiled in on
// iOS. This file used to skip that include and go straight to the Apple
// frameworks below, so GEODE_IS_IOS was never defined here on any
// platform: the #ifdef below was always false, this whole file compiled
// down to nothing, and iOS linking failed with "Undefined symbols ...
// _cbfDisplayLinkGetState / _cbfDisplayLinkStart" once smoothing.hpp's
// (correctly-guarded) calls had nothing to link against. Must come first.
#include <Geode/Geode.hpp>

#ifdef GEODE_IS_IOS

#import <Foundation/Foundation.h>
#import <QuartzCore/QuartzCore.h>
#include <atomic>
#include <cmath>
#include <dispatch/dispatch.h>

namespace {
std::atomic<double> g_targetTimestamp{0.0};
std::atomic<double> g_duration{1.0 / 60.0};
std::atomic<double> g_jitterEma{0.0};
std::atomic<bool> g_started{false};
} // namespace

@interface CBFDisplayLinkObserver : NSObject
@property(nonatomic, strong) CADisplayLink *link;
- (void)tick:(CADisplayLink *)link;
@end

@implementation CBFDisplayLinkObserver

- (void)tick:(CADisplayLink *)link {
  // Jitter is measured as the gap between CONSECUTIVE callbacks' own
  // timestamps vs. the nominal duration -- NOT (targetTimestamp -
  // timestamp) within a single callback, which under normal pacing is
  // already how `duration` itself is essentially defined and so stays
  // near-zero even across a dropped frame. A real stutter/dropped-frame
  // shows up as this inter-callback interval diverging from duration.
  static double s_lastTimestamp = 0.0;
  double duration = link.duration > 0.0 ? link.duration : (1.0 / 60.0);
  double jitter = 0.0;
  if (s_lastTimestamp > 0.0) {
    double measuredInterval = link.timestamp - s_lastTimestamp;
    jitter = std::abs(measuredInterval - duration);
  }
  s_lastTimestamp = link.timestamp;

  double prevJitterEma = g_jitterEma.load(std::memory_order_relaxed);
  double newJitterEma = prevJitterEma * 0.85 + jitter * 0.15;

  g_targetTimestamp.store(link.targetTimestamp, std::memory_order_relaxed);
  g_duration.store(duration, std::memory_order_relaxed);
  g_jitterEma.store(newJitterEma, std::memory_order_relaxed);
}

@end

namespace {
CBFDisplayLinkObserver *g_observer = nil;
}

extern "C" void cbfDisplayLinkStart() {
  bool expected = false;
  if (!g_started.compare_exchange_strong(expected, true))
    return;
  // CADisplayLink must be created/added on a thread that actually pumps a
  // run loop (main thread); dispatch here so it's safe regardless of which
  // thread the mod's own init code happens to call this from.
  dispatch_async(dispatch_get_main_queue(), ^{
    g_observer = [CBFDisplayLinkObserver new];
    g_observer.link =
        [CADisplayLink displayLinkWithTarget:g_observer
                                     selector:@selector(tick:)];
    [g_observer.link addToRunLoop:[NSRunLoop mainRunLoop]
                           forMode:NSRunLoopCommonModes];
  });
}

extern "C" void cbfDisplayLinkGetState(double *outTargetTimestamp,
                                       double *outDuration,
                                       double *outJitterEma,
                                       bool *outStarted) {
  *outTargetTimestamp = g_targetTimestamp.load(std::memory_order_relaxed);
  *outDuration = g_duration.load(std::memory_order_relaxed);
  *outJitterEma = g_jitterEma.load(std::memory_order_relaxed);
  // Reports "has the link been created", not "has it fired a callback
  // yet" -- there's a real, short window right after cbfDisplayLinkStart()
  // where it's true but outTargetTimestamp is still 0.0 (dispatched to the
  // main queue, not yet run). The caller checks outTargetTimestamp <= 0.0
  // too, specifically to cover that window.
  *outStarted = g_started.load(std::memory_order_relaxed);
}

#endif // GEODE_IS_IOS
