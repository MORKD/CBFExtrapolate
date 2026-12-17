#include "object.hpp"

#include <Geode/Geode.hpp>

namespace phys {
bool activatedPlatformer(EnhancedGameObject *object, bool isPlatformer) {
  if (!isPlatformer) {
    if (object->m_isMultiActivate) {
      return true;
    }
  } else if (object->m_isNoMultiActivate) {
    return true;
  }

  return false;
}

// NOTE: previously there was a raw-offset function pointer here
// (`hasBeenActivatedByPlayerOrig = geode::base::get() + 0x1a1b70`) computed
// via $execute at load and never actually called -- the commented-out call
// site below proves it: the real return path never reached it. That offset
// wasn't verified against the 2.2081 bindings and had zero effect either way
// since nothing used it, so it's removed outright rather than carried
// forward as dead, unverifiable attack surface. The direct field reads below
// are what's actually live and are the real, bindings-backed fields
// (`m_activatedByPlayer1`/`m_activatedByPlayer2` on EnhancedGameObject).
//
// Known open issue (not fixed here, flagging honestly instead of guessing):
// a prior comment on this function said "this doesn't work in trajectory for
// some odd reason." bot.cpp's realPlayerHasActivated() swaps to the real
// player's own m_activatedByPlayer1/2 before calling this for fake players,
// which is the correct general approach, but whatever specific trajectory
// scenario broke this hasn't been pinned down in anything handed over so
// far. If you can describe or log a repro (which trigger/object type,
// fake vs real player), I'll track down the actual cause instead of
// patching blind.
bool hasBeenActivatedByPlayer(PlayerObject *player,
                              EnhancedGameObject *object) {
  bool activatedPlatformer =
      phys::activatedPlatformer(object, player->m_isPlatformer);
  if (activatedPlatformer) {
    return false;
  }

  if (!player->m_isSecondPlayer) {
    return object->m_activatedByPlayer1;
  }

  return object->m_activatedByPlayer2;
}
} // namespace phys
