#include "object.hpp"

#include <Geode/Geode.hpp>

namespace phys {
bool activatedPlatformer(EnhancedGameObject *object, bool isPlatformer) {
  if (!object)
    return false;

  if (!isPlatformer) {
    return object->m_isMultiActivate;
  }

  // Platformer defaults to multi-activate unless m_isNoMultiActivate is set
  return !object->m_isNoMultiActivate;
}

bool hasBeenActivatedByPlayer(PlayerObject *player,
                              EnhancedGameObject *object) {
  if (!player || !object)
    return false;

  if (phys::activatedPlatformer(object, player->m_isPlatformer)) {
    return false;
  }

  if (!player->m_isSecondPlayer) {
    return object->m_activatedByPlayer1;
  }

  return object->m_activatedByPlayer2;
}
} // namespace phys
