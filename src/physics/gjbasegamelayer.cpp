#include "collisions.hpp"

#include <Geode/Enums.hpp>
#include <Geode/Geode.hpp>
#include <algorithm>

#include "bot/bot.hpp"
#include "gravity.hpp"
#include "player.hpp"
#include "trajectory/trajectory.hpp"

namespace phys {
int checkPlayerCollisions(GJBaseGameLayer *gameLayer, PlayerObject *player) {
  player->m_wasTeleported = false;
  player->m_ringJumpRelated = false;
  player->m_collidedTopMinY = 0.0;
  player->m_collidedBottomMaxY = 0.0;
  player->m_collidedLeftMaxX = 0.0;
  player->m_collidedRightMinX = 0.0;

  player->m_wasOnSlope = player->m_isOnSlope;
  player->m_isOnSlope = false;

  bool isOnGround = player->m_isOnGround2;
  player->m_isOnGround4 = isOnGround;
  if (isOnGround && !player->m_platformerMovingLeft &&
      !player->m_platformerMovingRight && player->m_maybeSlidingTime > 0) {
    player->m_maybeSlidingTime = 0;
    player->m_maybeSlidingStartTime = player->m_totalTime;
  }

  if (player->m_unk669) {
    player->m_currentPotentialSlope = nullptr;
  }
  // `addedSlope` tracks the slope(s) just inserted into m_potentialSlopeMap
  // below but is never read afterwards -- left over from an incomplete
  // port; kept as-is (not deleted) since removing it would hide that this
  // function may still be missing logic that was meant to consume it.
  [[maybe_unused]] GameObject *addedSlope;
  player->m_unk669 = true;
  player->m_potentialSlopeMap.clear();
  GameObject *currentSlope = player->m_currentPotentialSlope;
  if (currentSlope) {
    player->m_potentialSlopeMap.insert(
        {currentSlope->m_uniqueID, currentSlope});
    addedSlope = currentSlope;
  }

  currentSlope = player->m_currentSlope;
  if (currentSlope) {
    player->m_potentialSlopeMap.insert(
        {currentSlope->m_uniqueID, currentSlope});
    addedSlope = currentSlope;
  }

  // Shrinks the effective gameplay-bounds angle offset for a resized
  // vehicle (ships/UFOs etc. with m_vehicleSize != 1) so a smaller hitbox
  // doesn't get flagged out-of-bounds any earlier than a full-size one.
  float vehicleSizeAngleCorrection = 0.0;
  float vehicleSize = player->m_vehicleSize;
  float unkAngle = player->m_unkAngle1;
  if (vehicleSize != 1.0) {
    vehicleSizeAngleCorrection = (1.0 - vehicleSize) * unkAngle * 0.5;
  }
  float unkAngleHalved = unkAngle * 0.5;
  float angleTransformed = (unkAngleHalved + 90.0) - vehicleSizeAngleCorrection;

  bool groundExists =
      !gameLayer->m_gameState.m_isFreeMode &&
      (player->m_isShip || player->m_isBird || player->m_isDart ||
       player->m_isSwing || player->m_isBall || player->m_isSpider ||
       gameLayer->m_gameState.m_isDualMode);

  player->m_isOutOfBounds = false;

  bool exceededBounds = false;

  if (gameLayer->m_isPlatformer) {
    auto playerPosition = player->getPosition();
    if (playerPosition.x < -30.0) {
      player->m_platformerXVelocity = 0.0;
      player->setPosition({-30.0, playerPosition.y});
    }
  } else if (player->m_isGoingLeft) {
    exceededBounds = player->getPosition().x < -30.0;
  }

  if (angleTransformed <= player->getPosition().y ||
      (groundExists &&
       (player->m_isShip || player->m_isBird || player->m_isDart ||
        player->m_isSwing || player->m_isBall || player->m_isSpider ||
        gameLayer->m_gameState.m_isDualMode))) {
    if (player->getPosition().y >
        (float)(vehicleSizeAngleCorrection + gameLayer->m_maxGameplayY)) {
      exceededBounds = true;
    }
  } else if (player->m_isUpsideDown) {
    if (player->m_lastFlipTime != 0 &&
        player->m_totalTime - player->m_lastFlipTime < 0.1) {
      auto playerPosition = player->getPosition();
      player->setPosition({-1.0842022e-19, playerPosition.x});
      player->hitGround(nullptr, true);
      player->updateCollide(PlayerCollisionDirection::Top, nullptr);
      player->m_isOnGround2 = false;
      return 0;
    }
    exceededBounds = true;
  }

  // `player->m_isOutOfBounds` was zeroed above but, before this fix, never
  // got the result of the three `exceededBounds` checks above written back
  // to it -- the flag that is supposed to carry this result out of the
  // function was computed and then silently discarded every time. The
  // game's own (non-hooked) per-frame logic reads m_isOutOfBounds to decide
  // whether the player has left the level bounds, so leaving this unwired
  // meant the fake/extrapolated player could never be flagged out-of-bounds
  // no matter how far it went.
  player->m_isOutOfBounds = exceededBounds;

  return 0;
}

// NOTE (incomplete port): `touchedObject`, `playerRect`, `collisionMargin`
// and `signedCollisionMargin` below are all computed but none of them are
// read or used to mutate `player`/`object` before the `return 0;` -- this
// function doesn't yet do anything observable. Rather than silently delete
// what's already been worked out (the margin math in particular took real
// effort to reconstruct and is very likely correct), this is left as a
// documented stub pending the rest of the port, same as
// `collidedWithSlopeInternal` just below it.
int collidedWithObjectInternal(PlayerObject *player, float, GameObject *object,
                               CCRect *p4, bool) {
  [[maybe_unused]] bool holdingLeft = player->m_holdingLeft;
  // Bug fix: this used to read m_holdingLeft here too (copy-paste from the
  // line above), so `holdingRight` could never independently reflect the
  // player's right-hold state. Doesn't change behavior yet since both are
  // still write-only (see the file-level note above), but it would have
  // produced the wrong value the moment this function started being used.
  [[maybe_unused]] bool holdingRight = player->m_holdingRight;
  if (player->m_leftPressedFirst) {
    holdingRight = false;
  } else {
    holdingLeft = false;
  }

  [[maybe_unused]] GameObject *touchedObject = nullptr;
  cocos2d::CCRect playerRect;
  if (p4->equals(cocos2d::CCRect{0.0, 0.0, 0.0, 0.0})) {
    touchedObject = object;
    playerRect = player->getObjectRect();
    if (object) {
      *p4 = object->getObjectRect();
      playerRect = object->getObjectRect();
    }
  } else {
    touchedObject = nullptr;
    playerRect = player->getObjectRect();
  }

  // Collision-bias margin in GD units: how far the player's rect is allowed
  // to overlap a solid before it counts as a real collision on that side.
  // Platformer mode (and being on/leaving a slope) widens it to 10, a
  // shrunk hitbox (m_stateScale > 0) widens it further to 15.
  float collisionMargin = 5.0;
  if (!player->m_isPlatformer || player->m_wasOnSlope || player->m_isOnSlope) {
    collisionMargin = 10.0;
  }
  collisionMargin = player->m_stateScale > 0 ? 15.0 : collisionMargin;

  // Same margin, sign-flipped when upside down (so it still means "toward
  // the ground" from the player's perspective), with vehicle-specific and
  // slope-exit adjustments layered on top.
  double signedCollisionMargin =
      player->m_isUpsideDown ? -collisionMargin : collisionMargin;
  if ((player->m_isShip || player->m_isBird || player->m_isDart ||
       player->m_isSwing) &&
      !player->m_isPlatformer) {
    signedCollisionMargin = player->m_isUpsideDown ? -6.0 : 6.0;
  }
  if (player->m_wasOnSlope) {
    signedCollisionMargin +=
        (player->m_isUpsideDown ? -1.0 : 1.0) * player->unk_584;
  }

  return 0;
}

void preSlopeCollision(PlayerObject *player, float dt, GameObject *slope) {
  if (slope->m_uniqueID == player->m_collidingWithSlopeId)
    return;

  cocos2d::CCRect playerRect = player->getObjectRect();
  cocos2d::CCRect slopeRect = slope->getObjectRect();

  int slopeDir = slope->m_slopeDirection;

  // Set but never read in either branch below -- harmless (it's only ever
  // used to record that a candidate collision rect was built), kept as-is
  // rather than deleted since it may be intended for a future early-out or
  // for debugging; not clear enough to safely repurpose.
  [[maybe_unused]] bool someBool = false;

  // True for the slope-direction values that face "left" in this encoding
  // (directions 0-4, plus 6); selects which side of the slope's bounding
  // rect this function treats as the approach edge.
  bool isLeftFacingSlopeDir = false;
  if ((slopeDir < 5) || slopeDir == 6) {
    isLeftFacingSlopeDir = true;
  }

  // Bitmask test against slopeDir (0x6a = 0b1101010, i.e. directions
  // 1,3,5,6); computed but not read afterwards anywhere in this function --
  // genuinely unknown purpose, not renamed to avoid implying a meaning that
  // hasn't actually been confirmed.
  [[maybe_unused]] bool unk2 = false;
  if ((slopeDir < 7) && ((0x6aU >> (slopeDir & 0x1f) & 1) != 0)) {
    unk2 = true;
  }

  // Same collision-bias margin concept as collidedWithObjectInternal's
  // collisionMargin: 0 unless the player is a platformer currently on (or
  // just coming off) a slope, in which case it widens to 5 GD units before
  // the facing-side adjustment below is added to it.
  float slopeMargin = 5.0;
  if (!player->m_isPlatformer ||
      (!player->m_wasOnSlope && !player->m_isOnSlope)) {
    slopeMargin = 0.0;
  }

  cocos2d::CCPoint pos = slope->getRealPosition();
  cocos2d::CCPoint diff = pos - slope->m_lastPosition;

  if (player->m_isSideways) {
    diff.x = diff.y;
  }

  float playerSpeed = player->m_playerSpeed * player->m_speedMultiplier * dt;
  float slopePosX = slope->getPosition().x;
  // Extra 1-unit margin bump applied only when the player is moving toward
  // the slope's leading edge (facing direction doesn't match "going left"),
  // on top of slopeMargin above.
  int facingMarginBump = 0;
  if (isLeftFacingSlopeDir) {
    if ((!player->m_isGoingLeft || player->m_isPlatformer ||
         diff.x < playerSpeed) &&
        slopePosX < slopeRect.origin.x) {
      facingMarginBump = (!player->m_isGoingLeft || player->m_isPlatformer) ? 0 : 1;
      slopeMargin += facingMarginBump;
      float heightDiff = slopeRect.size.height - (slopeMargin * 2);
      playerSpeed = slopeRect.origin.x;
      cocos2d::CCRect newPlayerRect = {playerSpeed,
                                       slopeMargin + slopeRect.origin.y, 1.0,
                                       heightDiff};
      someBool = true;
      if (newPlayerRect.intersectsRect(playerRect)) {
        player->collidedWithObjectInternal(dt, slope, newPlayerRect, false);
      }
    }
  } else if (player->m_isGoingLeft || player->m_isPlatformer ||
             (playerSpeed < diff.x)) {
    playerSpeed = slopeRect.getMaxX();
    if (playerSpeed < slopePosX) {
      facingMarginBump = (!player->m_isGoingLeft && !player->m_isPlatformer) ? 1 : 0;
      playerSpeed = (slopeRect.size.width + slopeRect.origin.x) - 1.0;
      slopeMargin += facingMarginBump;
      float heightDiff = slopeRect.size.height - (slopeMargin * 2);
      cocos2d::CCRect newPlayerRect = {playerSpeed,
                                       slopeMargin + slopeRect.origin.y, 1.0,
                                       heightDiff};
      someBool = true;
      if (newPlayerRect.intersectsRect(playerRect)) {
        player->collidedWithObjectInternal(dt, slope, newPlayerRect, false);
      }
    }
  }
}

void collidedWithSlopeInternal(PlayerObject *) {}

void activateForTrajectory(EffectGameObject *obj, PlayerObject *player) {
  auto bot = Bot::get();

  bot->trajectory().rememberActivatedObject(obj, player);
}

void bumpPlayerFromGJBGL(GJBaseGameLayer *pl, PlayerObject *player,
                         EffectGameObject *object) {
  if (pl->canBeActivatedByPlayer(player, object)) {
    cocos2d::CCPoint objPos = object->getPosition();

    player->m_lastPortalPos = objPos;
    activateForTrajectory(object, player);
    float force = 1.0;

    if (object->m_objectType == GameObjectType::PinkJumpPad) {
      if (player->m_isShip) {
        force = 0.35;
      } else if (player->m_isBird) {
        force = 0.4;
      } else if (player->m_isBall) {
        force = 0.7;
      } else if (player->m_isSpider) {
        force = 0.7;
      } else {
        force = 0.65;
      }
    } else if (object->m_objectType == GameObjectType::RedJumpPad) {
      if (player->m_isShip) {
        if (player->m_vehicleSize >= 1.0) {
          force = 0.63;
        } else {
          force = 0.95;
        }
      } else if (player->m_isBird) {
        if (player->m_vehicleSize >= 1.0) {
          force = 0.6;
        } else {
          force = 0.98;
        }
      } else {
        force = 1.25;
      }
    }
    player->m_lastActivatedPortal = object;
    phys::bumpPlayer(player, force, static_cast<int>(object->m_objectType),
                     false, object);
  }
}

void collisionCheckObjects(GJBaseGameLayer *pl, PlayerObject *player,
                           gd::vector<GameObject *> *objects, int objectCount,
                           float dt, bool enableSolids) {
  if (!pl || !player || !objects || objectCount <= 0)
    return;

  CCRect playerRect = player->getObjectRect();

  [[maybe_unused]] float playerMinX = playerRect.getMinX();
  [[maybe_unused]] float playerMaxX = playerRect.getMaxX();
  [[maybe_unused]] float playerMinY = playerRect.getMinY();
  [[maybe_unused]] float playerMaxY = playerRect.getMaxY();

  int maxIdx = std::min(objectCount, static_cast<int>(objects->size()));
  for (int i = 0; i < maxIdx; i++) {
    GameObject *object = (*objects)[i];

    if (!object)
      continue;

    if (object->m_objectType == GameObjectType::Decoration ||
        object->m_objectType == GameObjectType::CollisionObject ||
        object->m_objectType == GameObjectType::SecretCoin ||
        object->m_objectType == GameObjectType::UserCoin ||
        object->m_objectType == GameObjectType::Collectible ||
        object->m_objectType == GameObjectType::EnterEffectObject ||
        object->m_objectID == 286 || object->m_objectID == 287 ||
        object->m_isGroupDisabled || object->m_isDisabled)
      continue;

    if (object->m_objectType == GameObjectType::Solid ||
        object->m_objectType == GameObjectType::Breakable) {
      if (Bot::get()->trajectory().isFakePlayer(player) && !enableSolids) {
        continue;
      }

      if (pl->m_solidCollisionObjectsCount < pl->m_solidCollisionObjectsIndex &&
          static_cast<size_t>(pl->m_solidCollisionObjectsCount) <
              pl->m_solidCollisionObjects.size()) {
        pl->m_solidCollisionObjects[pl->m_solidCollisionObjectsCount] = object;
        pl->m_solidCollisionObjectsCount++;
      } else {
        pl->m_solidCollisionObjects.push_back(object);
        pl->m_solidCollisionObjectsCount++;
        pl->m_solidCollisionObjectsIndex++;
      }

      continue;
    }

    if (object == pl->m_anticheatSpike)
      continue;

    if (object->m_objectType == GameObjectType::Hazard ||
        object->m_objectType == GameObjectType::AnimatedHazard) {
      if (Bot::get()->trajectory().isFakePlayer(player)) {
        continue;
      }
      if (pl->m_hazardCollisionObjectsCount <
              pl->m_hazardCollisionObjectsIndex &&
          static_cast<size_t>(pl->m_hazardCollisionObjectsCount) <
              pl->m_hazardCollisionObjects.size()) {
        pl->m_hazardCollisionObjects[pl->m_hazardCollisionObjectsCount] =
            object;
        pl->m_hazardCollisionObjectsCount++;
      } else {
        pl->m_hazardCollisionObjects.push_back(object);
        pl->m_hazardCollisionObjectsCount++;
        pl->m_hazardCollisionObjectsIndex++;
      }

      continue;
    }

    auto bot = Bot::get();
    EffectGameObject *obj = static_cast<EffectGameObject *>(object);
    if (!obj)
      continue;

    if ((bot->trajectory().playerHasActivated(player, obj) ||
         bot->trajectory().realPlayerHasActivated(player, obj)) &&
        (object->m_objectType != GameObjectType::Slope))
      continue;

    cocos2d::CCRect rect;
    if (object->m_objectType == GameObjectType::Slope) {
      rect = object->getObjectRect(2.0, 2.0);
    } else {
      rect = object->getObjectRect();
    }

    if (object->m_objectRadius <= 0.0) {
      if (!playerRect.intersectsRect(rect))
        continue;
    } else if (!pl->playerCircleCollision(player, object)) {
      continue;
    }

    bool overlaps = true;
    bool fixRadius =
        pl->m_levelSettings && pl->m_levelSettings->m_fixRadiusCollision;

    if (object->m_shouldUseOuterOb &&
        (!fixRadius || object->m_objectRadius <= 0.0)) {
      OBB2D *box = object->getOrientedBox();
      player->updateOrientedBox();
      OBB2D *playerBox = ((GameObject *)(player))->getOrientedBox();
      if (box && playerBox) {
        overlaps = box->overlaps1Way(playerBox);
      }
    }

    if (object->m_objectType == GameObjectType::Slope) {
      rect = object->getObjectRect();
    }

    if (!overlaps)
      continue;
          switch (object->m_objectType) {
    case GameObjectType::InverseGravityPortal:
      player->m_lastPortalPos = object->getPosition();
      player->m_lastActivatedPortal = object;
      activateForTrajectory(obj, player);
      phys::flipGravity(player, true);
      playerMinX = player->getObjectRect().getMinX();
      playerMaxX = player->getObjectRect().getMaxX();
      playerMinY = player->getObjectRect().getMinY();
      playerMaxY = player->getObjectRect().getMaxY();
      break;
    case GameObjectType::NormalGravityPortal:
      player->m_lastPortalPos = object->getPosition();
      player->m_lastActivatedPortal = object;
      activateForTrajectory(obj, player);
      phys::flipGravity(player, false);
      playerMinX = player->getObjectRect().getMinX();
      playerMaxX = player->getObjectRect().getMaxX();
      playerMinY = player->getObjectRect().getMinY();
      playerMaxY = player->getObjectRect().getMaxY();
      break;
    case GameObjectType::GravityTogglePortal:
      player->m_lastPortalPos = object->getPosition();
      player->m_lastActivatedPortal = object;
      activateForTrajectory(obj, player);
      phys::flipGravity(player, !player->m_isUpsideDown);
      break;
    case GameObjectType::TeleportPortal:
      if (pl->canBeActivatedByPlayer(player, (EffectGameObject *)object)) {
        phys::teleportPlayer(pl, (TeleportPortalObject *)object, player);
        activateForTrajectory(obj, player);
      }
      break;
    case GameObjectType::Slope:
      if (!player->m_isSideways) {
        player->collidedWithSlopeInternal(dt, object, false);
      } else {
        cocos2d::CCRect emptyRect = cocos2d::CCRect{0.0, 0.0, 0.0, 0.0};

        player->handleRotatedCollisionInternal(dt, object, emptyRect, false,
                                               false, true);
      }

      playerMinX = player->getObjectRect().getMinX();
      playerMaxX = player->getObjectRect().getMaxX();
      playerMinY = player->getObjectRect().getMinY();
      playerMaxY = player->getObjectRect().getMaxY();

      break;
    case GameObjectType::CustomRing:
    case GameObjectType::DashRing:
    case GameObjectType::DropRing:
    case GameObjectType::GravityDashRing:
    case GameObjectType::GravityRing:
    case GameObjectType::GreenRing:
    case GameObjectType::PinkJumpRing:
    case GameObjectType::RedJumpRing:
    case GameObjectType::SpiderOrb:
    case GameObjectType::YellowJumpRing:
    case GameObjectType::TeleportOrb:
      if (player->m_touchingRings &&
          !player->m_touchingRings->containsObject(object)) {
        player->m_touchingRings->addObject(object);
      }
      player->m_touchedRings.insert(object->m_uniqueID);

      if (!player->m_isShip && !player->m_isBird && !player->m_isDart &&
          !player->m_isSwing && !((RingObject *)object)->m_isSpawnOnly) {
        phys::ringJump(player, (RingObject *)object);
        activateForTrajectory(obj, player);
      }
      break;
    case GameObjectType::YellowJumpPad:
    case GameObjectType::PinkJumpPad:
    case GameObjectType::RedJumpPad:
    case GameObjectType::SpiderPad:
      phys::bumpPlayerFromGJBGL(pl, player, obj);
      break;
    case GameObjectType::GravityPad: {
      bool isFacingDown = false;
      if (player->m_isSideways) {
        isFacingDown = object->isFacingLeft();
      } else {
        isFacingDown = object->isFacingDown();
      }

      bool canBeActivated = pl->canBeActivatedByPlayer(player, obj);
      if (player->m_isUpsideDown == isFacingDown && canBeActivated) {
        if (obj->m_isReverse) {
          player->reversePlayer(obj);
        }

        player->m_lastPortalPos = obj->getPosition();
        player->m_lastActivatedPortal = obj;
        activateForTrajectory(obj, player);

        phys::propellPlayer(player, 0.8f, false, 10);
        phys::flipGravity(player, !isFacingDown);
        player->m_padRingRelated = true;
      }
      break;
    }
    case GameObjectType::MiniSizePortal:
      if (pl->canBeActivatedByPlayer(player, obj)) {
        player->m_lastPortalPos = obj->getPosition();
        player->m_lastActivatedPortal = obj;
        activateForTrajectory(obj, player);

        phys::togglePlayerScale(player, true);
      }
      break;
    case GameObjectType::RegularSizePortal:
      if (pl->canBeActivatedByPlayer(player, obj)) {
        player->m_lastPortalPos = obj->getPosition();
        player->m_lastActivatedPortal = obj;
        activateForTrajectory(obj, player);

        phys::togglePlayerScale(player, false);
      }
      break;
    case GameObjectType::Special:
      if (object->m_objectID == 0x743) {
        player->m_stateHitHead = 2;
      } else if (object->m_objectID == 0x6db) {
        player->m_stateDartSlide = 2;
      } else if (object->m_objectID == 0x715) {
        player->m_stateNoAutoJump = 2;
      } else if (object->m_objectID == 0x725 && player->m_isDashing) {
        phys::stopDashing(player);
        player->m_jumpBuffered = false;
      } else if (object->m_objectID == 0xb32) {
        player->m_stateFlipGravity = 2;
      } else if (object->m_objectID == 2069 || object->m_objectID == 3645) {
        player->m_stateForce = 2;
        ForceBlockGameObject *forceBlock = (ForceBlockGameObject *)object;
        int forceID = forceBlock->m_forceID;
        if (forceID > 0) {
          if (player->m_jumpPadRelated.count(forceID)) {
            if (player->m_jumpPadRelated.at(forceID)) {
              break;
            }
          }
          player->m_jumpPadRelated.insert({forceID, true});
        }

        CCPoint force = forceBlock->calculateForceToTarget(player);
        player->m_stateForceVector += force;
      }
      break;
    case GameObjectType::CubePortal:
    case GameObjectType::ShipPortal:
    case GameObjectType::BallPortal:
    case GameObjectType::UfoPortal:
    case GameObjectType::WavePortal:
    case GameObjectType::SpiderPortal:
    case GameObjectType::SwingPortal:
    case GameObjectType::RobotPortal:
      activatingPortal(pl, player, obj);
      break;
    case GameObjectType::EnterEffectObject:
    case GameObjectType::Modifier:
      obj->activatedByPlayer(player);

      if (obj->m_isTouchTriggered) {
        phys::triggerObject(obj, pl, player);
      }
      break;
    default:
      break;
    }
  }
}

void triggerObject(EffectGameObject *object, GJBaseGameLayer *pl,
                   PlayerObject *player) {
  if (!object || !pl || !player)
    return;

  auto bot = Bot::get();
  bool isFake = (bot->trajectory().unsafeInner()->m_fakePlayer1 == player ||
                 bot->trajectory().unsafeInner()->m_fakePlayer2 == player);

  switch (object->m_objectID) {
  case 200:
    if (!isFake)
      *(float *)(&pl->m_gameState.m_timeModRelated) = 0.7f;
    break;
  case 201:
    if (!isFake)
      *(float *)(&pl->m_gameState.m_timeModRelated) = 0.9f;
    break;
  case 202:
    if (!isFake)
      *(float *)(&pl->m_gameState.m_timeModRelated) = 1.1f;
    break;
  case 203:
    if (!isFake)
      *(float *)(&pl->m_gameState.m_timeModRelated) = 1.3f;
    break;
  case 1334:
    if (!isFake)
      *(float *)(&pl->m_gameState.m_timeModRelated) = 1.6f;
    break;
  case 2066: {
    if (object->m_followCPP) {
      break;
    }

    bool isP2 = bot->trajectory().unsafeInner()->m_fakePlayer2 == player;
    if (!object->m_targetPlayer2 && !isP2) {
      player->m_gravityMod = object->m_gravityValue;
    }
    if (object->m_targetPlayer2 && isP2) {
      player->m_gravityMod = object->m_gravityValue;
    }
    break;
  }
  case 2900: {
    RotateGameplayGameObject *rotateObj = (RotateGameplayGameObject *)object;
    player->rotateGameplay(
        rotateObj->m_moveDirection, rotateObj->m_groundDirection,
        rotateObj->m_editVelocity, rotateObj->m_velocityModX,
        rotateObj->m_velocityModY, rotateObj->m_overrideVelocity,
        rotateObj->m_dontSlide);
    break;
  }
  case 3022: {
    phys::teleportPlayer(pl, (TeleportPortalObject *)object, player);
    break;
  }
  default: {
    break;
  }
  }

  phys::activateForTrajectory(object, player);
}

void checkSpawnObjects(GJBaseGameLayer *pl, PlayerObject *player) {
  if (!pl || !player || !pl->m_spawnObjects)
    return;

  CCPoint position = player->getPosition();

  cocos2d::CCArray *objects =
      (cocos2d::CCArray *)pl->m_spawnObjects->objectForKey(
          pl->m_gameState.m_currentChannel);
  if (!objects) {
    return;
  }

  const int channel = pl->m_gameState.m_currentChannel;
  const auto &related0 = pl->m_gameState.m_spawnChannelRelated0;
  const auto &related1 = pl->m_gameState.m_spawnChannelRelated1;
  auto startIt = related0.find(channel);
  auto backIt = related1.find(channel);
  int startingIndex = startIt == related0.end() ? 0 : startIt->second;
  bool goingBack = backIt != related1.end() && backIt->second;

  for (int i = startingIndex;
       static_cast<unsigned int>(i) < objects->count(); i++) {
    SpawnTriggerGameObject *object =
        (SpawnTriggerGameObject *)objects->objectAtIndex(i);
    if (!object)
      continue;
    if (object->m_objectID != 2066 && object->m_objectID != 2900 &&
        object->m_objectID != 3022 && object->m_objectID != 901) {
      continue;
    }

    CCPoint objectPos = object->m_speedStart;

    if (player->m_isSideways) {
      if (goingBack) {
        if (objectPos.y < position.y)
          break;
      } else {
        if (objectPos.y > position.y)
          break;
      }
    } else {
      if (goingBack) {
        if (objectPos.x < position.x)
          break;
      } else {
        if (objectPos.x > position.x)
          break;
      }
    }

    if (object->m_isGroupDisabled)
      continue;
    auto bot = Bot::get();
    if (bot->trajectory().playerHasActivated(player, object) ||
        bot->trajectory().realPlayerHasActivated(player, object))
      continue;

    if (!object->m_isTouchTriggered) {
      phys::triggerObject(object, pl, player);
    }
  }
}
} // namespace phys
