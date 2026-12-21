#include "gjbasegamelayer.hpp"

#include <Geode/Geode.hpp>
#include <cmath>

namespace phys {
cocos2d::CCArray *getGroup(GJBaseGameLayer *pl, int groupID) {
  if (!pl)
    return nullptr;

  if (groupID < 0)
    groupID = 0;
  if (groupID > 9999)
    groupID = 9999;

  cocos2d::CCArray *group = nullptr;
  if (static_cast<size_t>(groupID) < pl->m_groups.size()) {
    group = pl->m_groups[groupID];
  } else if (pl->m_groupDict) {
    group = static_cast<cocos2d::CCArray *>(
        pl->m_groupDict->objectForKey(groupID));
  }

  if (!group) {
    group = cocos2d::CCArray::create();
    if (pl->m_groupDict) {
      pl->m_groupDict->setObject(group, groupID);
    }
    if (static_cast<size_t>(groupID) < pl->m_groups.size()) {
      pl->m_groups[groupID] = group;
    }
  }

  return group;
}

float redirectPlayerForce(PlayerObject *player, float force,
                          float /* forceMod */, float /* forceMin */,
                          float /* forceMax */) {
  if (!player)
    return 0.f;

  cocos2d::CCPoint velocityCoords = cocos2d::CCPoint{
      (float)player->m_platformerXVelocity, (float)player->m_yVelocity};

  cocos2d::CCPoint p = velocityCoords;

  // Angle (radians) between the requested force direction and the player's
  // current velocity vector; rotating velocityCoords by this below is what
  // actually redirects the velocity toward `force`'s direction.
  float redirectAngleRadians =
      force * 0.017453292f - atan2f(velocityCoords.y, velocityCoords.x);
  if (redirectAngleRadians != 0.0f) {
    float v11 = std::sin(redirectAngleRadians);
    float v12 = std::cos(redirectAngleRadians);

    p = cocos2d::CCPoint{
        (float)(velocityCoords.x * v11) - (float)(velocityCoords.y * v12),
        (float)(velocityCoords.x * v12) + (float)(velocityCoords.y * v11)};
  }

  velocityCoords = p;

  if (player->m_isSideways) {
    float x = velocityCoords.x;
    velocityCoords.x = velocityCoords.y;
    velocityCoords.y = x;
  }

  player->m_yVelocity = velocityCoords.y;
  player->m_isAccelerating = true;
  if (player->m_isPlatformer) {
    player->m_platformerXVelocity = velocityCoords.x;
    player->m_affectedByForces = true;
  }

  return static_cast<float>(player->m_yVelocity);
}

void teleportPlayer(GJBaseGameLayer *pl, TeleportPortalObject *object,
                    PlayerObject *player) {
  if (!pl || !object)
    return;
  if (!player) {
    player = pl->m_player1;
    if (!player)
      return;
  }
  player->m_wasTeleported = true;

  if (object->m_orangePortal) {
    CCPoint bluePortalStartPos = object->getStartPos();
    CCPoint orangePortalStartPos = object->m_orangePortal->getStartPos();
    object->m_teleportYOffset = orangePortalStartPos.y - bluePortalStartPos.y;
  }

  cocos2d::CCPoint playerPos = player->getPosition();
  TeleportPortalObject *destination = object->m_orangePortal;
  if (!destination) {
    int targetGroupID = object->m_targetGroupID;
    if (targetGroupID > 0) {
      cocos2d::CCArray *group = getGroup(pl, targetGroupID);
      int groupLength = group ? static_cast<int>(group->count()) : 0;

      if (groupLength > 0) {
        int idx = 0;
        if (groupLength > 1) {
          // Picks a uniformly random destination among several teleport
          // portals sharing the same target group ID.
          float randomFraction = (float)rand() / (float)RAND_MAX;
          if (randomFraction >= 1.0f)
            randomFraction = 0.0f;
          idx = static_cast<int>(randomFraction * groupLength);
        }

        destination = static_cast<TeleportPortalObject *>(
            group->objectAtIndex(idx));
      }
    }
  }

  if (destination) {
    CCPoint destinationPos;
    CCPoint portalPos = object->getPosition();
    player->m_lastPortalPos = object->getPosition();
    player->m_lastActivatedPortal = object;
    player->m_fallStartY = 0.0;
    if (object->m_objectID == 0x2eb) {
      float dy = object->m_teleportYOffset;
      portalPos = object->getRealPosition();

      destinationPos =
          cocos2d::CCPoint{player->getPosition().x, portalPos.y + dy};
    } else {
      destinationPos = destination->getPosition();
    }
    if (object->m_saveOffset) {
      portalPos = object->getRealPosition();

      portalPos -= playerPos;
      destinationPos -= portalPos;
    }
    if (object->m_ignoreX) {
      destinationPos.x = playerPos.x;
    }
    if (object->m_ignoreY) {
      destinationPos.y = playerPos.y;
    }
    player->setPosition(destinationPos);
  }

  if (object->m_gravityMode > 0) {
    bool gravity = false;

    if (object->m_gravityMode == 2) {
      gravity = true;
    } else if (object->m_gravityMode == 3) {
      gravity = !player->m_isUpsideDown;
    }

    phys::flipGravity(player, gravity);
  }

  float forceRelated;
  if (destination) {
    float gravityForceMod = 90.0f;
    int objectID = object->m_objectID;
    if (objectID == 0x26 || objectID == 0x2eb || objectID == 0x2ed ||
        objectID == 0x810 || objectID == 0xb56) {
      gravityForceMod = 180.0f;
    }

    float flipMod = (float)(object->isFlipX() ? 0xb4 : 1);
    forceRelated = flipMod + (gravityForceMod - destination->getRotationX());

  } else {
    float flipMod = (float)(object->isFlipX() ? 0xb4 : 1);
    forceRelated = flipMod - object->getRotationX();
  }

  if (object->m_redirectForceEnabled) {
    phys::redirectPlayerForce(player, forceRelated, object->m_redirectForceMod,
                              object->m_redirectForceMin,
                              object->m_redirectForceMax);
  } else {
    if (object->m_staticForceEnabled) {
      float force = object->m_staticForce;
      if (force == 0.0f && !object->m_staticForceAdditive) {
        player->m_isAccelerating = false;
        player->m_yVelocity = 0.0;
        if (player->m_isPlatformer) {
          player->m_platformerXVelocity = 0.0;
          player->m_affectedByForces = false;
        }
      } else {
        float forceMod = forceRelated * 0.01745329f;
#ifdef GEODE_IS_WINDOWS
        cocos2d::CCPoint p = cocos2d::ccpForAngle(forceMod);
#else
        cocos2d::CCPoint p = CCPoint{
            (float)std::cos((float)forceMod),
            (float)std::sin((float)forceMod),
        };
#endif

        float length = p.getLength();
        if (length > 0.0f) {
          cocos2d::CCPoint forceVector = p * (force / length);
          if (player->m_isSideways) {
            float x = forceVector.x;
            forceVector.x = forceVector.y;
            forceVector.y = x;
          }

          player->m_isAccelerating = true;
          double newYVelocity = forceVector.y;
          if (object->m_staticForceAdditive) {
            newYVelocity += player->m_yVelocity;
          }
          player->m_yVelocity = newYVelocity;
          if (player->m_isPlatformer) {
            double newXVelocity = forceVector.x;
            if (object->m_staticForceAdditive) {
              newXVelocity += player->m_platformerXVelocity;
            }
            player->m_platformerXVelocity = newXVelocity;
            player->m_affectedByForces = true;
          }
        }
      }
    }
  }

  if (object->m_snapGround) {
    player->m_lastGroundedPos = player->getPosition();
  }
}
} // namespace phys

