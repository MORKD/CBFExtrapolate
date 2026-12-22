#include "bot/bot.hpp"
#include "physics/collisions.hpp"
#include "physics/gjbasegamelayer.hpp"
#include "physics/player.hpp"
#include "smoothing.hpp"
#include "telemetry.hpp"
#include "timestamp.hpp"
#include "trajectory/trajectory.hpp"
#include <Geode/Geode.hpp>
#include <Geode/binding/DashRingObject.hpp>
#include <Geode/binding/GameManager.hpp>
#include <Geode/binding/LevelSettingsObject.hpp>
#include <Geode/binding/PauseLayer.hpp>
#include <Geode/modify/EnhancedGameObject.hpp>
#include <Geode/modify/GJBaseGameLayer.hpp>
#include <Geode/modify/GJGroundLayer.hpp>
#include <Geode/modify/PlayLayer.hpp>
#include <Geode/modify/PlayerObject.hpp>
#include <Geode/modify/RingObject.hpp>
#include <algorithm>
#include <cmath>
#include <unordered_set>
#include <vector>

using namespace geode::prelude;

static bool g_softToggle = false;
static bool g_extrapolating = false;
static bool g_cbfSoftToggle = false;
static double g_springHalfLifeMs = 1.2;
static bool g_enableRotHermite = true;
static bool g_enableCamQuintic = true;

// The GD version this build's PlayerObject field layout was hand-verified
// against (see the "Bindings contract" comment above CBF_SYNCED_PLAYER_FIELDS
// further down) -- keep this in sync with mod.json's "gd" value whenever that
// changes. This is deliberately a *runtime* check on top of
// CBF_SYNCED_PLAYER_FIELDS's compile-time one: the compile-time check only
// catches a field being renamed/removed outright, but Geode bindings have
// shipped silent offset/ABI corrections before without renaming anything, so
// this still compiles clean while reading the wrong memory. A version
// mismatch here is the earliest, loudest signal that syncFakePlayer and the
// rest of physics/* need re-verifying against the new
// geode-sdk/bindings GeometryDash.bro before this build should be trusted.
constexpr const char *kVerifiedGDVersion = "2.2081";

$on_mod(Loaded) {
  if (auto actualGDVersion = Loader::get()->getGameVersion();
      actualGDVersion != kVerifiedGDVersion) {
    geode::log::warn(
        "[CBFExtrapolate] Running against GD {}, but this build's player "
        "field sync (syncFakePlayer / CBF_SYNCED_PLAYER_FIELDS in main.cpp) "
        "and physics/* were only hand-verified against GD {}. The mod will "
        "still load, but if GD's PlayerObject layout changed underneath this "
        "version, extrapolated physics can be subtly wrong without crashing "
        "or failing to compile. Re-verify against the matching "
        "geode-sdk/bindings GeometryDash.bro before trusting this build on "
        "this GD version.",
        actualGDVersion, kVerifiedGDVersion);
  }

  g_softToggle = Mod::get()->getSettingValue<bool>("soft-toggle");
  listenForSettingChanges<bool>("soft-toggle",
                                [](bool value) { g_softToggle = value; });

  if (Mod::get()->hasSetting("spring-halflife")) {
    g_springHalfLifeMs = Mod::get()->getSettingValue<double>("spring-halflife");
    listenForSettingChanges<double>(
        "spring-halflife", [](double value) { g_springHalfLifeMs = value; });
  }
  if (Mod::get()->hasSetting("rotation-hermite")) {
    g_enableRotHermite = Mod::get()->getSettingValue<bool>("rotation-hermite");
    listenForSettingChanges<bool>("rotation-hermite", [](bool value) {
      g_enableRotHermite = value;
    });
  }
  if (Mod::get()->hasSetting("camera-quintic")) {
    g_enableCamQuintic = Mod::get()->getSettingValue<bool>("camera-quintic");
    listenForSettingChanges<bool>(
        "camera-quintic", [](bool value) { g_enableCamQuintic = value; });
  }
  if (auto m = Loader::get()->getLoadedMod("syzzi.click_between_frames")) {
    g_cbfSoftToggle = m->getSettingValue<bool>("soft-toggle");
    listenForSettingChanges<bool>(
        "soft-toggle", [](bool value) { g_cbfSoftToggle = value; }, m);
  }
  if (Mod::get()->hasSetting("debug-telemetry")) {
    telemetry::Sink::get().setEnabled(
        Mod::get()->getSettingValue<bool>("debug-telemetry"));
    listenForSettingChanges<bool>("debug-telemetry", [](bool value) {
      telemetry::Sink::get().setEnabled(value);
    });
  }
}

static void extrapolatePushButton(PlayerObject *player, PlayerButton button) {
  player->pushButton(button);
}

static void extrapolateReleaseButton(PlayerObject *player,
                                     PlayerButton button) {
  player->releaseButton(button);
}

struct PlayerState {
  CCPoint lastPos = {0, 0};
  CCPoint lastVel = {0, 0};
  CCPoint prevVel = {0, 0};
  float lastRot = 0.f;
  double rotVel = 0.0;
  double lastTime = 0.0;
  double prevTime = 0.0;
  float lastDt = 0.f;
  int lastSteps = 0;
  int steps = 0;
  double prog = 0.0;
  double tickTime = 0.0;
  bool isDead = false;
  bool rotVelInit = false;
  double rotUnwrappedHist[5] = {};
  double rotTimeHist[5] = {};
  int rotHistCount = 0;
  double lastUnwrappedRot = 0.0;
  math_ceiling::HybridQuinticSpring2D visualSpring;
};

// ---------------------------------------------------------------------------
// Bindings contract (read this before touching syncFakePlayer or the trail/
// particle sync list below).
//
// mod.json pins this mod to exactly GD/Geode-bindings 2.2081 on every
// platform. Every `PlayerObject::m_*` field this file touches was verified
// against geode-sdk/bindings 2.2081/GeometryDash.bro at that version, not
// assumed. If you ever bump mod.json's "gd" versions to target a newer GD
// build:
//   1. CBF_SYNCED_PLAYER_FIELDS below is syncFakePlayer's single source of
//      truth -- every field the fake player needs copied from the real one
//      lives in that one list, and nowhere else.
//   2. If a field was renamed or removed upstream, CBF_SYNCED_PLAYER_FIELDS
//      (and the hand-written special cases right after it in syncFakePlayer)
//      will fail to COMPILE against the new bindings -- that's the loud,
//      immediate signal for a renamed/removed field.
//   3. A field that instead silently changed offset/meaning without being
//      renamed would still compile clean, which the kVerifiedGDVersion
//      runtime check right above (in $on_mod(Loaded)) exists to catch: it
//      logs a warning the moment the mod runs against a GD build other than
//      the one this file was last verified against, even though nothing
//      failed to build.
//   4. The particle/trail field list a little further down (candidates[] in
//      shiftTrailAndParticleNodes) has no compile-time guard at all since it
//      reads CCNode* pointers that exist on every GD build regardless of
//      version; re-verify those field names by hand against the new .bro
//      instead, and bump kVerifiedGDVersion once you have.
#define CBF_SYNCED_PLAYER_FIELDS(X)                                          \
  X(m_position)                                                              \
  X(m_positionX)                                                             \
  X(m_positionY)                                                             \
  X(m_unmodifiedPositionX)                                                   \
  X(m_unmodifiedPositionY)                                                   \
  X(m_lastPosition)                                                          \
  X(m_lastPortalPos)                                                         \
  X(m_yVelocity)                                                             \
  X(m_platformerXVelocity)                                                   \
  X(m_xVelocityRelated)                                                      \
  X(m_xVelocityRelated2)                                                     \
  X(m_gravity)                                                               \
  X(m_gravityMod)                                                            \
  X(m_speedMultiplier)                                                       \
  X(m_playerSpeed)                                                           \
  X(m_vehicleSize)                                                           \
  X(m_isUpsideDown)                                                          \
  X(m_isOnGround)                                                            \
  X(m_isOnGround2)                                                           \
  X(m_isOnGround3)                                                           \
  X(m_isOnGround4)                                                           \
  X(m_isOnSlope)                                                             \
  X(m_wasOnSlope)                                                            \
  X(m_slopeRotation)                                                         \
  X(m_slopeAngle)                                                            \
  X(m_slopeAngleRadians)                                                     \
  X(m_currentSlope)                                                          \
  X(m_currentPotentialSlope)                                                 \
  X(m_lastGroundObject)                                                      \
  X(m_preLastGroundObject)                                                   \
  X(m_maybeLastGroundObject)                                                 \
  X(m_collidingWithSlopeId)                                                  \
  X(m_slopeFlipGravityRelated)                                               \
  X(m_potentialSlopeMap)                                                     \
  X(m_collidedObject)                                                        \
  X(m_collidingWithLeft)                                                     \
  X(m_collidingWithRight)                                                    \
  X(m_isCollidingWithSlope)                                                  \
  X(m_maybeIsColliding)                                                      \
  X(m_maybeTouchedBreakableBlock)                                            \
  X(m_touchedPad)                                                            \
  X(m_isGoingLeft)                                                           \
  X(m_isSideways)                                                            \
  X(m_lastCollisionBottom)                                                   \
  X(m_lastCollisionTop)                                                      \
  X(m_lastCollisionLeft)                                                     \
  X(m_lastCollisionRight)                                                    \
  X(m_collidedTopMinY)                                                       \
  X(m_collidedBottomMaxY)                                                    \
  X(m_collidedLeftMaxX)                                                      \
  X(m_collidedRightMinX)                                                     \
  X(m_touchedRings)                                                          \
  X(m_touchedRing)                                                           \
  X(m_touchedCustomRing)                                                     \
  X(m_touchedGravityPortal)                                                  \
  X(m_ringRelatedSet)                                                        \
  X(m_lastActivatedPortal)                                                   \
  X(m_holdingLeft)                                                           \
  X(m_holdingRight)                                                          \
  X(m_holdingButtons)                                                        \
  X(m_jumpBuffered)                                                          \
  X(m_wasJumpBuffered)                                                       \
  X(m_hasEverJumped)                                                         \
  X(m_isDashing)                                                             \
  X(m_isDead)                                                                \
  X(m_inputsLocked)                                                          \
  X(m_totalTime)                                                             \
  X(m_isShip)                                                                \
  X(m_isBird)                                                                \
  X(m_isBall)                                                                \
  X(m_isDart)                                                                \
  X(m_isRobot)                                                               \
  X(m_isSpider)                                                              \
  X(m_isSwing)                                                               \
  X(m_stateHitHead)                                                          \
  X(m_stateDartSlide)                                                        \
  X(m_stateNoAutoJump)                                                       \
  X(m_stateFlipGravity)                                                      \
  X(m_stateForce)                                                            \
  X(m_stateForceVector)                                                      \
  X(m_jumpPadRelated)                                                        \
  X(m_dashX)                                                                 \
  X(m_dashY)                                                                 \
  X(m_dashAngle)                                                             \
  X(m_dashStartTime)                                                         \
  X(m_dashRing)

static void syncFakePlayer(PlayerObject *fake, PlayerObject *real) {
  if (!fake || !real)
    return;
  fake->copyAttributes(real);
  fake->setPosition(real->getPosition());
  fake->setRotation(real->getRotation());

  // Every plain field-for-field copy lives in CBF_SYNCED_PLAYER_FIELDS
  // above; add new fields there, not here.
#define CBF_COPY_FIELD(name) fake->name = real->name;
  CBF_SYNCED_PLAYER_FIELDS(CBF_COPY_FIELD)
#undef CBF_COPY_FIELD

  // The handful of fields below aren't plain copies (they need a setter, a
  // deep copy of a list, or a deliberately different value on the fake
  // player), so they stay hand-written rather than going in the X-macro.
  fake->setFlipY(real->isFlipY());
  fake->setFlipX(real->isFlipX());

  if (fake->m_touchingRings && real->m_touchingRings) {
    fake->m_touchingRings->removeAllObjects();
    for (unsigned int i = 0; i < real->m_touchingRings->count(); i++) {
      fake->m_touchingRings->addObject(real->m_touchingRings->objectAtIndex(i));
    }
  }
  if (fake->m_collisionLogTop)
    fake->m_collisionLogTop->removeAllObjects();
  if (fake->m_collisionLogBottom)
    fake->m_collisionLogBottom->removeAllObjects();
  if (fake->m_collisionLogLeft)
    fake->m_collisionLogLeft->removeAllObjects();
  if (fake->m_collisionLogRight)
    fake->m_collisionLogRight->removeAllObjects();

  fake->m_playEffects = false;

  if (fake->m_waveTrail && fake->m_waveTrail->m_pointArray)
    fake->m_waveTrail->m_pointArray->removeAllObjects();
  if (fake->m_regularTrail)
    fake->m_regularTrail->stopStroke();
  if (fake->m_shipStreak)
    fake->m_shipStreak->stopStroke();
}

// Particle/streak visual-parity sync: during the one visit() call per
// frame where the real player is temporarily repositioned to its smoothed
// visual position, these emitters/trails would otherwise stay anchored to
// wherever the last real (non-smoothed) engine tick put them, visibly
// detaching from the icon. Shifting them by the same delta and restoring
// right after keeps them glued without touching particle lifetimes (only
// CCNode::setPosition is called, nothing about emission state).
//
// Field names verified against geode-sdk/bindings 2.2081/GeometryDash.bro
// (the exact GD/Geode version this mod targets per mod.json) rather than
// assumed: m_playerGroundParticles, m_ufoClickParticles, m_dashParticles,
// m_robotBurstParticles (all CCParticleSystemQuad*), m_regularTrail,
// m_shipStreak (both CCMotionStreak*) all exist exactly as named. Note:
// m_shipClickParticles and m_vehicleGroundParticles are confirmed real
// cocos2d::CCParticleSystemQuad* fields (GD 2.2081 GeometryDash.bro) and are
// now synced below, same as the other particle emitters.
//
// m_iconSprite / m_vehicleSprite are also confirmed real and are included:
// collisions.hpp's activatingPortal() already sets both of them to the
// player's own absolute `position` in the same statement as
// `player->setPosition(position)` (see the toggle*Mode block above it), which
// is direct in-repo proof they are kept in absolute world coordinates in
// lockstep with the player, not auto-following local-space children -- so
// they belong in this same shift/restore list.
//
// m_robotSprite, m_spiderSprite and m_iconGlow are ALSO confirmed real and
// CCNode-derived (GJRobotSprite : CCAnimatedSprite : cocos2d::CCSprite,
// GJSpiderSprite : GJRobotSprite, per GeometryDash.bro), but there is no
// equivalent in-repo evidence here for whether they are absolute-positioned
// siblings (safe to shift, like the fields below) or ordinary local-space
// children of the player node (where shifting by the same world-space delta
// would double-apply the movement and overshoot on screen). Rather than
// guess the node architecture, they are deliberately left out until that's
// confirmed -- say the word and I'll either find confirming evidence or you
// can confirm in-game which it is.
constexpr int kTrailSyncNodeCount = 10;

static void shiftTrailAndParticleNodes(PlayerObject *player, CCPoint shift,
                                       CCNode **outNodes, CCPoint *outOrigPos,
                                       int &outCount) {
  outCount = 0;
  if (!player || (shift.x == 0.f && shift.y == 0.f))
    return;
  CCNode *candidates[kTrailSyncNodeCount] = {
      player->m_playerGroundParticles, player->m_ufoClickParticles,
      player->m_dashParticles,        player->m_robotBurstParticles,
      player->m_regularTrail,          player->m_shipStreak,
      player->m_shipClickParticles,   player->m_vehicleGroundParticles,
      player->m_iconSprite,           player->m_vehicleSprite};
  for (CCNode *node : candidates) {
    if (!node)
      continue;
    outOrigPos[outCount] = node->getPosition();
    node->setPosition(outOrigPos[outCount] + shift);
    outNodes[outCount] = node;
    ++outCount;
  }
}

static void restoreTrailAndParticleNodes(CCNode **nodes,
                                         const CCPoint *origPos, int count) {
  for (int i = 0; i < count; ++i) {
    nodes[i]->setPosition(origPos[i]);
  }
}

static bool isFakePlayer(PlayerObject *player);

static void cleanUpFakePlayer(PlayerObject *&player) {
  if (!player)
    return;
  if (Bot::get()->trajectory().m_fakePlayer1 == player)
    Bot::get()->trajectory().m_fakePlayer1 = nullptr;
  if (Bot::get()->trajectory().unsafeInner()->m_fakePlayer1 == player)
    Bot::get()->trajectory().unsafeInner()->m_fakePlayer1 = nullptr;
  if (Bot::get()->trajectory().m_fakePlayer2 == player)
    Bot::get()->trajectory().m_fakePlayer2 = nullptr;
  if (Bot::get()->trajectory().unsafeInner()->m_fakePlayer2 == player)
    Bot::get()->trajectory().unsafeInner()->m_fakePlayer2 = nullptr;
  player->release();
  player = nullptr;
}

class $modify(MyBGL, GJBaseGameLayer) {
  struct CameraState {
    float cameraFlip, cameraWidthOffset, cameraHeightOffset;
    float cameraUnzoomedHeightOffset, targetCameraHeightOffset;
    bool calculateTargetHeightOffset, staticCameraShake, skipCameraShake;
    float cameraWidth, cameraHeight, cameraUnzoomedX, halfCameraWidth, unk31f8;
    bool unk322a;
    cocos2d::CCPoint cameraPosition, cameraOffset;
    float cameraZoom, cameraAngle;
  };

  CameraState saveCameraState() {
    CameraState s;
    s.cameraFlip = m_cameraFlip;
    s.cameraWidthOffset = m_cameraWidthOffset;
    s.cameraHeightOffset = m_cameraHeightOffset;
    s.cameraUnzoomedHeightOffset = m_cameraUnzoomedHeightOffset;
    s.targetCameraHeightOffset = m_targetCameraHeightOffset;
    s.calculateTargetHeightOffset = m_calculateTargetHeightOffset;
    s.staticCameraShake = m_staticCameraShake;
    s.skipCameraShake = m_skipCameraShake;
    s.cameraWidth = m_cameraWidth;
    s.cameraHeight = m_cameraHeight;
    s.cameraUnzoomedX = m_cameraUnzoomedX;
    s.halfCameraWidth = m_halfCameraWidth;
    s.unk31f8 = m_unk31f8;
    s.unk322a = m_unk322a;
    s.cameraPosition = m_gameState.m_cameraPosition;
    s.cameraOffset = m_gameState.m_cameraOffset;
    s.cameraZoom = m_gameState.m_cameraZoom;
    s.cameraAngle = m_gameState.m_cameraAngle;
    return s;
  }

  void restoreCameraState(const CameraState &s) {
    m_cameraFlip = s.cameraFlip;
    m_cameraWidthOffset = s.cameraWidthOffset;
    m_cameraHeightOffset = s.cameraHeightOffset;
    m_cameraUnzoomedHeightOffset = s.cameraUnzoomedHeightOffset;
    m_targetCameraHeightOffset = s.targetCameraHeightOffset;
    m_calculateTargetHeightOffset = s.calculateTargetHeightOffset;
    m_staticCameraShake = s.staticCameraShake;
    m_skipCameraShake = s.skipCameraShake;
    m_cameraWidth = s.cameraWidth;
    m_cameraHeight = s.cameraHeight;
    m_cameraUnzoomedX = s.cameraUnzoomedX;
    m_halfCameraWidth = s.halfCameraWidth;
    m_unk31f8 = s.unk31f8;
    m_unk322a = s.unk322a;
    m_gameState.m_cameraPosition = s.cameraPosition;
    m_gameState.m_cameraOffset = s.cameraOffset;
    m_gameState.m_cameraZoom = s.cameraZoom;
    m_gameState.m_cameraAngle = s.cameraAngle;
  }

  struct GroundState {
    float x, y, scaleX, scaleY, rotation, offset, unk;
    bool showGround, showGround1, showGround2, cameraRotated;
  };

  GroundState saveGroundState(GJGroundLayer *g) {
    GroundState s = {0};
    if (g) {
      s.x = g->getPositionX();
      s.y = g->getPositionY();
      s.scaleX = g->getScaleX();
      s.scaleY = g->getScaleY();
      s.rotation = g->getRotation();
      s.offset = g->m_ground1Offset;
      s.unk = g->m_unk1cc;
      s.showGround = g->m_showGround;
      s.showGround1 = g->m_showGround1;
      s.showGround2 = g->m_showGround2;
      s.cameraRotated = g->m_cameraRotated;
    }
    return s;
  }

  void restoreGroundState(GJGroundLayer *g, const GroundState &s) {
    if (g) {
      g->setPositionX(s.x);
      g->setPositionY(s.y);
      g->setScaleX(s.scaleX);
      g->setScaleY(s.scaleY);
      g->setRotation(s.rotation);
      g->m_ground1Offset = s.offset;
      g->m_unk1cc = s.unk;
      g->m_showGround = s.showGround;
      g->m_showGround1 = s.showGround1;
      g->m_showGround2 = s.showGround2;
      g->m_cameraRotated = s.cameraRotated;
    }
  }

  // Position/scale/rotation snapshot for a single CCNode layer (object
  // layer, background, in/above-shader object layers). visit() saves one of
  // these per layer before extrapolating the camera, then restores it
  // verbatim if that extrapolation actually ran (cameraExtrapolated) --
  // replaces what used to be 4 loose orig*Pos/Scale/Rot locals per layer.
  struct NodeTransformSnapshot {
    cocos2d::CCNode *node = nullptr;
    cocos2d::CCPoint position = {0.f, 0.f};
    float scaleX = 1.f, scaleY = 1.f, rotation = 0.f;

    void save(cocos2d::CCNode *n) {
      node = n;
      if (node) {
        position = node->getPosition();
        scaleX = node->getScaleX();
        scaleY = node->getScaleY();
        rotation = node->getRotation();
      }
    }

    void restore() const {
      if (!node)
        return;
      node->setPosition(position);
      node->setScaleX(scaleX);
      node->setScaleY(scaleY);
      node->setRotation(rotation);
    }
  };

  struct SavedNodeState {
    cocos2d::CCNode *node;
    cocos2d::CCPoint position;
    float rotation, scaleX, scaleY;
    bool visible;
    unsigned char opacity;
    bool hasOpacity;
  };

  void saveNodePositionsRecursive(cocos2d::CCNode *node,
                                  std::vector<SavedNodeState> &saved) {
    if (!node)
      return;
    unsigned char opacity = 255;
    bool hasOpacity = false;
    if (auto rgba = dynamic_cast<cocos2d::CCRGBAProtocol *>(node)) {
      opacity = rgba->getOpacity();
      hasOpacity = true;
    }
    saved.push_back({node, node->getPosition(), node->getRotation(),
                     node->getScaleX(), node->getScaleY(), node->isVisible(),
                     opacity, hasOpacity});
    if (node->getChildren()) {
      for (auto *child :
           geode::cocos::CCArrayExt<cocos2d::CCNode *>(node->getChildren())) {
        saveNodePositionsRecursive(child, saved);
      }
    }
  }

  void collectAliveNodesRecursive(cocos2d::CCNode *node,
                                  std::unordered_set<cocos2d::CCNode *> &alive) {
    if (!node)
      return;
    alive.insert(node);
    if (node->getChildren()) {
      for (auto *child :
           geode::cocos::CCArrayExt<cocos2d::CCNode *>(node->getChildren())) {
        collectAliveNodesRecursive(child, alive);
      }
    }
  }

  void restoreNodePositions(const std::vector<SavedNodeState> &saved,
                            cocos2d::CCNode *root) {
    if (!root || saved.empty())
      return;
    m_fields->m_aliveNodes.clear();
    collectAliveNodesRecursive(root, m_fields->m_aliveNodes);
    for (const auto &state : saved) {
      if (m_fields->m_aliveNodes.contains(state.node)) {
        state.node->setPosition(state.position);
        state.node->setRotation(state.rotation);
        state.node->setScaleX(state.scaleX);
        state.node->setScaleY(state.scaleY);
        state.node->setVisible(state.visible);
        if (state.hasOpacity) {
          if (auto rgba = dynamic_cast<cocos2d::CCRGBAProtocol *>(state.node))
            rgba->setOpacity(state.opacity);
        }
      }
    }
  }

  struct Fields {
    PlayerState p1;
    PlayerState p2;
    math_ceiling::CameraQuinticTracker camTracker;
    PlayerObject *m_fakePlayer1 = nullptr;
    PlayerObject *m_fakePlayer2 = nullptr;
    bool m_enableSolidCollisions = true;
    double m_teleportYOffset = 0.0;

    std::vector<SavedNodeState> m_savedGroundChildren1;
    std::vector<SavedNodeState> m_savedGroundChildren2;
    std::vector<SavedNodeState> m_savedMiddleground;
    std::unordered_set<cocos2d::CCNode *> m_aliveNodes;

    ~Fields() {
      cleanUpFakePlayer(m_fakePlayer1);
      cleanUpFakePlayer(m_fakePlayer2);
    }
  };

  static void onModify(auto &self) {
    (void)self.setHookPriority("GJBaseGameLayer::update", Priority::VeryEarly);
    (void)self.setHookPriority("GJBaseGameLayer::visit", Priority::VeryLate);
    (void)self.setHookPriority("GJBaseGameLayer::flipGravity",
                               Priority::VeryEarly);
    (void)self.setHookPriority("GJBaseGameLayer::collisionCheckObjects",
                               Priority::VeryEarly);
    (void)self.setHookPriority("GJBaseGameLayer::teleportPlayer",
                               Priority::VeryEarly);
    (void)self.setHookPriority("GJBaseGameLayer::toggleFlipped",
                               Priority::VeryEarly);
  }

  void flipGravity(PlayerObject *player, bool gravity, bool unk) {
    if (g_softToggle) {
      GJBaseGameLayer::flipGravity(player, gravity, unk);
      return;
    }
    if (isFakePlayer(player))
      phys::flipGravity(player, gravity);
    else
      GJBaseGameLayer::flipGravity(player, gravity, unk);
  }

  void teleportPlayer(TeleportPortalObject *obj, PlayerObject *player) {
    if (g_softToggle) {
      GJBaseGameLayer::teleportPlayer(obj, player);
      return;
    }
    if (isFakePlayer(player)) {
      double yBefore = player->getPositionY();
      phys::teleportPlayer(this, obj, player);
      m_fields->m_teleportYOffset += (player->getPositionY() - yBefore);
    } else {
      GJBaseGameLayer::teleportPlayer(obj, player);
    }
  }

  void collisionCheckObjects(PlayerObject *player,
                             gd::vector<GameObject *> *objects, int length,
                             float dt) {
    if (g_softToggle) {
      GJBaseGameLayer::collisionCheckObjects(player, objects, length, dt);
      return;
    }
    if (isFakePlayer(player))
      phys::collisionCheckObjects(this, player, objects, length, dt,
                                  m_fields->m_enableSolidCollisions);
    else
      GJBaseGameLayer::collisionCheckObjects(player, objects, length, dt);
  }

  void toggleFlipped(bool flip, bool noEffects) {
    if (g_softToggle) {
      GJBaseGameLayer::toggleFlipped(flip, noEffects);
      return;
    }
    if (g_extrapolating)
      return;
    GJBaseGameLayer::toggleFlipped(flip, noEffects);
  }

  void update(float dt) override {
    auto playLayer = geode::cast::typeinfo_cast<PlayLayer *>(this);
    bool isPlatformer = (m_player1 && m_player1->m_isPlatformer) ||
                        (m_player2 && m_player2->m_isPlatformer);
    if (g_softToggle || !playLayer || isPlatformer) {
      GJBaseGameLayer::update(dt);
      return;
    }

    m_fields->p1.steps = 0;
    m_fields->p2.steps = 0;
    GJBaseGameLayer::update(dt);

    if (m_objectLayer) {
      m_fields->camTracker.recordBaseTick(m_objectLayer->getPosition(),
                                          getCurrentTimestamp());
    }
    for (int i = 0; i < 2; ++i) {
      auto &state = (i == 0) ? m_fields->p1 : m_fields->p2;
      auto player = (i == 0) ? m_player1 : m_player2;
      if (player) {
        if (state.steps > 0) {
          state.tickTime = state.lastDt;
          state.lastSteps = state.steps;
        } else {
          state.lastSteps = 0;
        }
      }
    }
  }

  PlayerObject *createFakePlayer(bool isPlayer2) {
    auto player = PlayerObject::create(1, 1, this, this, true);
    if (player) {
      player->retain();
      player->setVisible(false);
      player->m_isSecondPlayer = isPlayer2;
      player->m_playEffects = false;
      this->addChild(player);
    }
    return player;
  }

  void visit() override {
    auto playLayer = geode::cast::typeinfo_cast<PlayLayer *>(this);
    if (!playLayer) {
      GJBaseGameLayer::visit();
      return;
    }

    bool isPlatformer = (m_player1 && m_player1->m_isPlatformer) ||
                        (m_player2 && m_player2->m_isPlatformer);
    bool paused = playLayer->getChildByType<PauseLayer>(0) != nullptr ||
                  CCDirector::sharedDirector()
                          ->getRunningScene()
                          ->getChildByType<PauseLayer>(0) != nullptr;
    if (g_softToggle || paused || isPlatformer || playLayer->isFlipping()) {
      GJBaseGameLayer::visit();
      return;
    }

    GJGameState origGameState = m_gameState;
    auto origTweenActions = m_gameState.m_tweenActions;
    auto origCameraOffset = m_gameState.m_cameraOffset;
    auto origCameraZoom = m_gameState.m_cameraZoom;
    auto origCameraAngle = m_gameState.m_cameraAngle;
    auto origCameraPosition = m_gameState.m_cameraPosition;
    bool origResetActiveObjects = m_resetActiveObjects;

    bool hasCBF = !g_cbfSoftToggle || m_clickBetweenSteps;
    bool origPlayerDied = m_playerDied;
    bool hasP1 = m_player1 != nullptr;
    bool hasP2 = m_player2 != nullptr;
        if (m_objectLayer) {
      if (hasP1) {
        if (!m_fields->m_fakePlayer1 ||
            m_fields->m_fakePlayer1->getParent() != this) {
          cleanUpFakePlayer(m_fields->m_fakePlayer1);
          m_fields->m_fakePlayer1 = createFakePlayer(false);
        }
        Bot::get()->trajectory().m_fakePlayer1 = m_fields->m_fakePlayer1;
        Bot::get()->trajectory().unsafeInner()->m_fakePlayer1 =
            m_fields->m_fakePlayer1;
      }
      if (hasP2) {
        if (!m_fields->m_fakePlayer2 ||
            m_fields->m_fakePlayer2->getParent() != this) {
          cleanUpFakePlayer(m_fields->m_fakePlayer2);
          m_fields->m_fakePlayer2 = createFakePlayer(true);
        }
        Bot::get()->trajectory().m_fakePlayer2 = m_fields->m_fakePlayer2;
        Bot::get()->trajectory().unsafeInner()->m_fakePlayer2 =
            m_fields->m_fakePlayer2;
      }
    }
    Bot::get()->trajectory().deactivateAllRemembered();

    CCPoint origP1 = {0, 0}, origP1Rob = {0, 0};
    float origP1Rot = 0.f;
    bool simulatedP1 = false;
    CCNode *trailNodesP1[kTrailSyncNodeCount] = {};
    CCPoint trailOrigPosP1[kTrailSyncNodeCount] = {};
    int trailCountP1 = 0;

    CCPoint origP2 = {0, 0}, origP2Rob = {0, 0};
    float origP2Rot = 0.f;
    bool simulatedP2 = false;
    CCNode *trailNodesP2[kTrailSyncNodeCount] = {};
    CCPoint trailOrigPosP2[kTrailSyncNodeCount] = {};
    int trailCountP2 = 0;

    bool hasObj = m_objectLayer != nullptr;
    NodeTransformSnapshot objLayerSnap;
    objLayerSnap.save(m_objectLayer);

    GroundState groundState1 = saveGroundState(m_groundLayer);
    GroundState groundState2 = saveGroundState(m_groundLayer2);

    m_fields->m_savedGroundChildren1.clear();
    m_fields->m_savedGroundChildren2.clear();
    m_fields->m_savedMiddleground.clear();
    saveNodePositionsRecursive(m_groundLayer, m_fields->m_savedGroundChildren1);
    saveNodePositionsRecursive(m_groundLayer2,
                               m_fields->m_savedGroundChildren2);
    saveNodePositionsRecursive(m_middleground, m_fields->m_savedMiddleground);

    NodeTransformSnapshot inShaderSnap;
    inShaderSnap.save(m_inShaderObjectLayer);

    NodeTransformSnapshot aboveShaderSnap;
    aboveShaderSnap.save(m_aboveShaderObjectLayer);

    NodeTransformSnapshot bgSnap;
    bgSnap.save(m_background);

    bool dead = m_playerDied;
    auto timing = math_ceiling::getDisplayAlignedTiming(getCurrentTimestamp());

    auto stepPlayerRange = [&](PlayerObject *player, PlayerState &state,
                               double startTime, double endTime,
                               double timeScale, bool &outHitSolid) {
      double dtSeconds = std::max(0.0, endTime - startTime);
      if (dtSeconds <= 0.0)
        return;

      g_extrapolating = true;
      double remaining = dtSeconds * timeScale * 60.0;
      while (remaining > 0.0) {
        double currentStep = std::min(remaining, 0.25);
        float delta = static_cast<float>(currentStep);

        m_fields->m_enableSolidCollisions = true;
        player->m_playEffects = false;
        if (player->m_collisionLogTop)
          player->m_collisionLogTop->removeAllObjects();
        if (player->m_collisionLogBottom)
          player->m_collisionLogBottom->removeAllObjects();
        if (player->m_collisionLogLeft)
          player->m_collisionLogLeft->removeAllObjects();
        if (player->m_collisionLogRight)
          player->m_collisionLogRight->removeAllObjects();

        int origNoAutoJump = player->m_stateNoAutoJump;
        int origDartSlide = player->m_stateDartSlide;
        int origHitHead = player->m_stateHitHead;
        int origFlipGravity = player->m_stateFlipGravity;

        player->update(delta);

        player->m_stateNoAutoJump = origNoAutoJump;
        player->m_stateDartSlide = origDartSlide;
        player->m_stateHitHead = origHitHead;
        player->m_stateFlipGravity = origFlipGravity;

        float yBefore = player->getPositionY();
        double yVelBefore = player->m_yVelocity;
        m_fields->m_teleportYOffset = 0.0;

        this->checkCollisions(player, delta, true);
        phys::checkSpawnObjects(this, player);

        if (player->m_isOnGround || player->m_isOnSlope ||
            player->m_stateDartSlide > 0 || player->m_lastCollisionTop > 0 ||
            player->m_lastCollisionBottom > 0 ||
            player->m_lastCollisionLeft > 0 ||
            player->m_lastCollisionRight > 0) {
          outHitSolid = true;
        }

        if (!player->m_isOnSlope && player->m_stateDartSlide <= 0) {
          float pushOutY =
              player->getPositionY() - yBefore - m_fields->m_teleportYOffset;
          if (player->m_lastCollisionLeft > 0 ||
              player->m_lastCollisionRight > 0) {
            if ((pushOutY > 0.01f && yVelBefore > 0.05) ||
                (pushOutY < -0.01f && yVelBefore < -0.05)) {
              float targetY = yBefore + m_fields->m_teleportYOffset;
              player->setPositionY(targetY);
              player->m_position.y = targetY;
              player->m_yVelocity = yVelBefore;
            }
          }
        }
        player->m_isDead = false;
        remaining -= currentStep;
      }
      m_fields->m_enableSolidCollisions = true;
      g_extrapolating = false;
    };

    auto extrapolatePlayer = [&](PlayerObject *player, PlayerState &state,
                                 const auto &pendingClicks, double tCurrent,
                                 double timeScale, bool &outHitSolid) {
      auto sortedClicks = pendingClicks;
      if (g_cbfSoftToggle && m_clickBetweenSteps) {
        double stepDuration = (0.25 / 60.0) / timeScale;
        for (auto &cmd : sortedClicks) {
          double elapsed = std::max(0.0, cmd.m_timestamp - state.lastTime);
          int stepIndex = static_cast<int>(elapsed / stepDuration);
          cmd.m_timestamp = state.lastTime + (stepIndex + 0.5) * stepDuration;
        }
      }
      std::sort(sortedClicks.begin(), sortedClicks.end(),
                [](const auto &a, const auto &b) {
                  return a.m_timestamp < b.m_timestamp;
                });

      double currentTime = state.lastTime;
      state.isDead = false;

      for (const auto &cmd : sortedClicks) {
        if (cmd.m_timestamp > currentTime && cmd.m_timestamp < tCurrent) {
          stepPlayerRange(player, state, currentTime, cmd.m_timestamp,
                          timeScale, outHitSolid);
          currentTime = cmd.m_timestamp;
          g_extrapolating = true;
          if (cmd.m_isPush)
            extrapolatePushButton(player, cmd.m_button);
          else
            extrapolateReleaseButton(player, cmd.m_button);
          g_extrapolating = false;
        }
      }
      if (tCurrent > currentTime) {
        stepPlayerRange(player, state, currentTime, tCurrent, timeScale,
                        outHitSolid);
      }
      player->m_isDead = false;
    };

     bool addedWaveTipP1 = false;
    bool addedWaveTipP2 = false;

    auto runPlayerVisualPipeline = [&](PlayerObject *realPlayer,
                                       PlayerObject *fakePlayer,
                                       PlayerState &state, bool isPlayer2,
                                       CCPoint &outOrigPos,
                                       CCPoint &outOrigRobPos,
                                       float &outOrigRot, bool &outSimFlag,
                                       bool &outAddedWaveTip,
                                       CCNode **outTrailNodes,
                                       CCPoint *outTrailOrigPos,
                                       int &outTrailCount) {
      if (!realPlayer || !fakePlayer || state.lastTime == 0.0 || dead)
        return;

      double tCurrent = timing.alignedTimestamp;
      double timeScale = m_gameState.m_timeWarp;
      if (state.prevTime > 0.0001 && state.lastTime > state.prevTime &&
          state.lastDt > 0.0001f) {
        double diff = state.lastTime - state.prevTime;
        if (diff > 0.001)
          timeScale = (state.lastDt / 60.0) / diff;
      }
      if (!std::isfinite(timeScale) || timeScale <= 0.0)
        timeScale = 1.0;

      double dtSeconds =
          std::clamp(tCurrent - state.lastTime, 0.0, 0.025 / timeScale);
      double tCurrentClamped = state.lastTime + dtSeconds;

      if (dtSeconds >= 0.0 && dtSeconds < 2.0) {
        auto pendingClicks = m_queuedButtons;
        pendingClicks.clear();
        if (hasCBF) {
          bool isTwoPlayer =
              m_levelSettings && m_levelSettings->m_twoPlayerMode;
          for (const auto &cmd : m_queuedButtons) {
            bool isTarget = isPlayer2 ? (cmd.m_isPlayer2 || !isTwoPlayer)
                                      : (!cmd.m_isPlayer2 || !isTwoPlayer);
            if (isTarget && cmd.m_timestamp > state.lastTime &&
                cmd.m_timestamp <= tCurrentClamped) {
              pendingClicks.push_back(cmd);
            }
          }
        }

        syncFakePlayer(fakePlayer, realPlayer);
        outOrigPos = realPlayer->getPosition();
        outOrigRobPos = realPlayer->m_position;
        outOrigRot = realPlayer->getRotation();
        outSimFlag = true;

        bool hitSolid = false;
        extrapolatePlayer(fakePlayer, state, pendingClicks, tCurrentClamped,
                          timeScale, hitSolid);

        auto rawFakePos = fakePlayer->getPosition();
        auto rawFakeRobPos = fakePlayer->m_position;
        if (realPlayer->m_stateDartSlide > 0 && !realPlayer->m_isOnSlope) {
          rawFakePos.y = outOrigPos.y;
          rawFakeRobPos.y = outOrigRobPos.y;
        }

        double targetRot = static_cast<double>(fakePlayer->getRotation());
        math_ceiling::Vec2d targetPos64(static_cast<double>(rawFakePos.x),
                                        static_cast<double>(rawFakePos.y));
        math_ceiling::Vec2d targetVel64(fakePlayer->getCurrentXVelocity(),
                                        fakePlayer->m_yVelocity);

        bool nearSolidBoundary = hitSolid || realPlayer->m_isOnGround ||
                                 realPlayer->m_isOnSlope ||
                                 realPlayer->m_stateDartSlide > 0;
        stepPlayerRange(fakePlayer, state, tCurrentClamped,
                        tCurrentClamped + (1.0 / (240.0 * timeScale)),
                        timeScale, nearSolidBoundary);
        math_ceiling::Vec2d lookaheadVel64(fakePlayer->getCurrentXVelocity(),
                                           fakePlayer->m_yVelocity);

        math_ceiling::Vec2d smoothedPos64 = state.visualSpring.filter(
            targetPos64, targetVel64, lookaheadVel64, tCurrent,
            timing.framePeriod, g_springHalfLifeMs, nearSolidBoundary,
            isPlayer2 ? 1 : 0, timeScale);

        CCPoint smoothedPos = smoothedPos64.toCCPoint();
        CCPoint springDelta = smoothedPos - rawFakePos;

        shiftTrailAndParticleNodes(realPlayer, smoothedPos - outOrigPos,
                                   outTrailNodes, outTrailOrigPos,
                                   outTrailCount);

        realPlayer->CCNode::setPosition(smoothedPos);
        realPlayer->m_position = rawFakeRobPos + springDelta;

        if (realPlayer->m_isDart && realPlayer->m_waveTrail &&
            realPlayer->m_waveTrail->m_pointArray) {
          realPlayer->m_waveTrail->addPoint(smoothedPos);
          outAddedWaveTip = true;
        }

        if (g_enableRotHermite) {
          if (dtSeconds > 1e-4) {
            double p0 = static_cast<double>(outOrigRot);
            double wrappedDelta = math_ceiling::shortestAngleDelta(p0, targetRot);
            double unwrappedDelta = math_ceiling::unwrapAngleDelta(
                p0, targetRot, state.rotVel, dtSeconds);

            double v0 = state.rotVel;
            int n = state.rotHistCount;
            if (n >= 5) {
              double dtAvg = (state.rotTimeHist[4] - state.rotTimeHist[0]) / 4.0;
              if (dtAvg > 1e-6) {
                const double *y = state.rotUnwrappedHist;
                v0 = (3.0 * y[0] - 16.0 * y[1] + 36.0 * y[2] - 48.0 * y[3] +
                      25.0 * y[4]) /
                     (12.0 * dtAvg);
              }
            } else if (n >= 3) {
              double dtAvg =
                  (state.rotTimeHist[n - 1] - state.rotTimeHist[n - 3]) / 2.0;
              if (dtAvg > 1e-6) {
                v0 = (state.rotUnwrappedHist[n - 3] -
                      4.0 * state.rotUnwrappedHist[n - 2] +
                      3.0 * state.rotUnwrappedHist[n - 1]) /
                     (2.0 * dtAvg);
              }
            }

            double v1 = unwrappedDelta / dtSeconds;
            if (n >= 4) {
              double yExt[5] = {state.rotUnwrappedHist[n - 4],
                                state.rotUnwrappedHist[n - 3],
                                state.rotUnwrappedHist[n - 2],
                                state.rotUnwrappedHist[n - 1],
                                state.lastUnwrappedRot + unwrappedDelta};
              double dtAvgExt = ((state.rotTimeHist[n - 1] + dtSeconds) -
                                 state.rotTimeHist[n - 4]) /
                                4.0;
              if (dtAvgExt > 1e-6) {
                v1 = (3.0 * yExt[0] - 16.0 * yExt[1] + 36.0 * yExt[2] -
                      48.0 * yExt[3] + 25.0 * yExt[4]) /
                     (12.0 * dtAvgExt);
              }
            }

            double tickSpanSec = std::max(
                dtSeconds,
                static_cast<double>(state.tickTime > 0.f ? state.tickTime
                                                         : 0.25f) /
                    (60.0 * timeScale));
            double u = std::clamp(dtSeconds / tickSpanSec, 0.0, 1.0);
            double pTickEnd = p0 + (unwrappedDelta / std::max(u, 1e-3));
            double m0 = v0 * tickSpanSec;
            double m1 = v1 * tickSpanSec;

            double smoothRot = math_ceiling::evalCubicHermiteAngle(
                p0, pTickEnd, m0, m1, u, tickSpanSec);
            realPlayer->setRotation(static_cast<float>(smoothRot));

            bool rotAliasSuspect = std::abs(unwrappedDelta - wrappedDelta) > 1.0;
            telemetry::Sink::get().noteRotationAliasCheck(rotAliasSuspect);
          } else {
            realPlayer->setRotation(static_cast<float>(targetRot));
          }
        }
      }
    };

    runPlayerVisualPipeline(m_player1, m_fields->m_fakePlayer1, m_fields->p1,
                            false, origP1, origP1Rob, origP1Rot, simulatedP1,
                            addedWaveTipP1, trailNodesP1, trailOrigPosP1,
                            trailCountP1);
    if (m_gameState.m_isDualMode) {
      runPlayerVisualPipeline(m_player2, m_fields->m_fakePlayer2, m_fields->p2,
                              true, origP2, origP2Rob, origP2Rot, simulatedP2,
                              addedWaveTipP2, trailNodesP2, trailOrigPosP2,
                              trailCountP2);
        }

     bool cameraExtrapolated = false;
    CameraState camState;

    if (hasObj && !dead && hasP1 && m_fields->p1.lastTime != 0.0) {
      double tCurrent = timing.alignedTimestamp;
      double timeScale = m_gameState.m_timeWarp;
      if (m_fields->p1.prevTime > 0.0001 &&
          m_fields->p1.lastTime > m_fields->p1.prevTime &&
          m_fields->p1.lastDt > 0.0001f) {
        double diff = m_fields->p1.lastTime - m_fields->p1.prevTime;
        if (diff > 0.001)
          timeScale = (m_fields->p1.lastDt / 60.0) / diff;
      }
      if (!std::isfinite(timeScale) || timeScale <= 0.0)
        timeScale = 1.0;

      double dtSeconds =
          std::clamp(tCurrent - m_fields->p1.lastTime, 0.0, 0.025 / timeScale);

      if (dtSeconds >= 0.0 && dtSeconds < 2.0) {
        camState = saveCameraState();
        cameraExtrapolated = true;

        float dtFloat = static_cast<float>(dtSeconds * timeScale);
        auto filteredTweens = m_gameState.m_tweenActions;
        filteredTweens.clear();
        for (const auto &[actionID, tween] : m_gameState.m_tweenActions) {
          if (actionID == 1 || actionID == 2 || actionID == 7 ||
              (actionID >= 10 && actionID <= 19) || actionID == 21 ||
              actionID == 22) {
            filteredTweens[actionID] = tween;
          }
        }
        m_gameState.m_tweenActions = filteredTweens;
        m_gameState.updateTweenActions(dtFloat);

        g_extrapolating = true;
        this->updateCamera(dtFloat);
        g_extrapolating = false;

        double dtSec64 = dtSeconds * timeScale;
        if (g_enableCamQuintic && m_fields->camTracker.hasHistory &&
            dtSec64 > 1e-6) {
          math_ceiling::Vec2d origObj64(objLayerSnap.position);
          math_ceiling::Vec2d targetObj64(m_objectLayer->getPosition());
          math_ceiling::Vec2d v1 = (targetObj64 - origObj64) * (1.0 / dtSec64);
          math_ceiling::Vec2d a1 =
              (v1 - m_fields->camTracker.currVel) * (1.0 / dtSec64);

          math_ceiling::Vec2d quinticObj64 = math_ceiling::evalQuinticHermite2D(
              origObj64, m_fields->camTracker.currVel,
              m_fields->camTracker.currAcc, targetObj64, v1, a1, 1.0, dtSec64);

          math_ceiling::Vec2d camCorrection64 = quinticObj64 - targetObj64;
          if (camCorrection64.lengthSq() < 2500.0) {
            CCPoint camCorrection = camCorrection64.toCCPoint();
            m_objectLayer->setPosition(quinticObj64.toCCPoint());
            if (m_inShaderObjectLayer)
              m_inShaderObjectLayer->setPosition(
                  m_inShaderObjectLayer->getPosition() + camCorrection);
            if (m_aboveShaderObjectLayer)
              m_aboveShaderObjectLayer->setPosition(
                  m_aboveShaderObjectLayer->getPosition() + camCorrection);
          }
        }
      }
    }

    GJBaseGameLayer::visit();

    restoreTrailAndParticleNodes(trailNodesP1, trailOrigPosP1, trailCountP1);
    restoreTrailAndParticleNodes(trailNodesP2, trailOrigPosP2, trailCountP2);

    if (hasP1 && addedWaveTipP1 && m_player1->m_waveTrail &&
        m_player1->m_waveTrail->m_pointArray &&
        m_player1->m_waveTrail->m_pointArray->count() > 0) {
      m_player1->m_waveTrail->m_pointArray->removeLastObject();
    }
    if (hasP2 && addedWaveTipP2 && m_player2->m_waveTrail &&
        m_player2->m_waveTrail->m_pointArray &&
        m_player2->m_waveTrail->m_pointArray->count() > 0) {
      m_player2->m_waveTrail->m_pointArray->removeLastObject();
    }
    if (cameraExtrapolated) {
      restoreCameraState(camState);
      m_gameState = origGameState;
      objLayerSnap.restore();
      restoreGroundState(m_groundLayer, groundState1);
      restoreGroundState(m_groundLayer2, groundState2);
      restoreNodePositions(m_fields->m_savedGroundChildren1, m_groundLayer);
      restoreNodePositions(m_fields->m_savedGroundChildren2, m_groundLayer2);
      restoreNodePositions(m_fields->m_savedMiddleground, m_middleground);
      bgSnap.restore();
      inShaderSnap.restore();
      aboveShaderSnap.restore();
    }
    if (hasP1 && simulatedP1) {
      m_player1->CCNode::setPosition(origP1);
      m_player1->m_position = origP1Rob;
      if (g_enableRotHermite)
        m_player1->setRotation(origP1Rot);
    }
    if (hasP2 && simulatedP2) {
      m_player2->CCNode::setPosition(origP2);
      m_player2->m_position = origP2Rob;
      if (g_enableRotHermite)
        m_player2->setRotation(origP2Rot);
    }
    m_playerDied = origPlayerDied;
    m_gameState.m_tweenActions = origTweenActions;
    m_resetActiveObjects = origResetActiveObjects;
    if (!cameraExtrapolated) {
      m_gameState.m_cameraOffset = origCameraOffset;
      m_gameState.m_cameraZoom = origCameraZoom;
      m_gameState.m_cameraAngle = origCameraAngle;
      m_gameState.m_cameraPosition = origCameraPosition;
    }
    m_fields->p1.steps = 0;
    m_fields->p2.steps = 0;
  }
};

static bool isFakePlayer(PlayerObject *player) {
  return Bot::get()->trajectory().isFakePlayer(player);
}

class $modify(MyPlayer, PlayerObject) {
  static void onModify(auto &self) {
    (void)self.setHookPriority("PlayerObject::update", Priority::VeryEarly);
    (void)self.setHookPriorityPre("PlayerObject::playDeathEffect",
                                  Priority::First - 100);
    (void)self.setHookPriority("PlayerObject::ringJump", Priority::VeryEarly);
    (void)self.setHookPriority("PlayerObject::bumpPlayer", Priority::VeryEarly);
    (void)self.setHookPriority("PlayerObject::propellPlayer",
                               Priority::VeryEarly);
    (void)self.setHookPriority("PlayerObject::startDashing",
                               Priority::VeryEarly);
    (void)self.setHookPriority("PlayerObject::spiderTestJumpInternal",
                               Priority::VeryEarly);
#ifdef GEODE_IS_WINDOWS
    (void)self.setHookPriority("PlayerObject::stopDashing",
                               Priority::VeryEarly);
#endif
  }

  void ringJump(RingObject *ring, bool unk) {
    if (g_softToggle) {
      PlayerObject::ringJump(ring, unk);
      return;
    }
    if (isFakePlayer(this))
      phys::ringJump(this, ring);
    else
      PlayerObject::ringJump(ring, unk);
  }

  void bumpPlayer(float force, int objectType, bool playEffect,
                  GameObject *object) {
    if (g_softToggle) {
      PlayerObject::bumpPlayer(force, objectType, playEffect, object);
      return;
    }
    if (isFakePlayer(this))
      phys::bumpPlayer(this, force, objectType, playEffect, object);
    else
      PlayerObject::bumpPlayer(force, objectType, playEffect, object);
  }

  void propellPlayer(float force, bool dontPlayEffect, int objectType) {
    if (g_softToggle) {
      PlayerObject::propellPlayer(force, dontPlayEffect, objectType);
      return;
    }
    if (isFakePlayer(this))
      phys::propellPlayer(this, force, dontPlayEffect, objectType);
    else
      PlayerObject::propellPlayer(force, dontPlayEffect, objectType);
  }

  void startDashing(DashRingObject *obj) {
    if (g_softToggle) {
      PlayerObject::startDashing(obj);
      return;
    }
    if (isFakePlayer(this))
      phys::startDashing(this, obj);
    else
      PlayerObject::startDashing(obj);
  }

#ifdef GEODE_IS_WINDOWS
  void stopDashing() {
    if (g_softToggle) {
      PlayerObject::stopDashing();
      return;
    }
    if (isFakePlayer(this))
      phys::stopDashing(this);
    else
      PlayerObject::stopDashing();
  }
#endif

  void playDeathEffect() {
    if (g_softToggle) {
      PlayerObject::playDeathEffect();
      return;
    }
    if (g_extrapolating || isFakePlayer(this))
      return;
    PlayerObject::playDeathEffect();
  }

  void update(float dt) override {
    if (g_softToggle || m_isPlatformer) {
      PlayerObject::update(dt);
      return;
    }
    auto gameLayer = this->m_gameLayer;
    MyBGL *myGL = nullptr;
    if (gameLayer && geode::cast::typeinfo_cast<PlayLayer *>(gameLayer))
      myGL = static_cast<MyBGL *>(gameLayer);

    if (isFakePlayer(this)) {
      PlayerObject::update(dt);
      this->m_isDead = false;
      return;
    }

    PlayerState *state = nullptr;
    if (myGL) {
      bool isP1 = (this == gameLayer->m_player1);
      state = &(isP1 ? myGL->m_fields->p1 : myGL->m_fields->p2);
    }

    CCPoint posBefore = this->getPosition();
    float rotBefore = this->getRotation();
    CCPoint velBefore = CCPoint(static_cast<float>(this->getCurrentXVelocity()),
                                static_cast<float>(this->m_yVelocity));

    if (state && state->steps == 0) {
      state->prevTime = state->lastTime;
      state->lastPos = posBefore;
      state->prevVel = velBefore;
      state->lastRot = rotBefore;
      state->lastDt = 0;
    }

    PlayerObject::update(dt);

    if (state) {
      double now = getCurrentTimestamp();
      double dtSec = static_cast<double>(dt) / 60.0;
      if (dtSec > 1e-6) {
        double prevVel = state->rotVelInit ? state->rotVel : 0.0;
        double unwrappedStep = math_ceiling::unwrapAngleDelta(
            static_cast<double>(rotBefore),
            static_cast<double>(this->getRotation()), prevVel, dtSec);
        double sample = unwrappedStep / dtSec;
        state->rotVel = sample;
        state->rotVelInit = true;

        if (state->rotHistCount > 0 && (now - state->lastTime) > 0.1) {
          state->rotHistCount = 0;
        }
        if (state->rotHistCount == 0) {
          state->lastUnwrappedRot = static_cast<double>(rotBefore);
          state->rotUnwrappedHist[0] = state->lastUnwrappedRot;
          state->rotTimeHist[0] = now - dtSec;
          state->rotHistCount = 1;
        }

        state->lastUnwrappedRot += unwrappedStep;
        if (state->rotHistCount < 5) {
          state->rotUnwrappedHist[state->rotHistCount] = state->lastUnwrappedRot;
          state->rotTimeHist[state->rotHistCount] = now;
          state->rotHistCount++;
        } else {
          for (int i = 0; i < 4; ++i) {
            state->rotUnwrappedHist[i] = state->rotUnwrappedHist[i + 1];
            state->rotTimeHist[i] = state->rotTimeHist[i + 1];
          }
          state->rotUnwrappedHist[4] = state->lastUnwrappedRot;
          state->rotTimeHist[4] = now;
        }
      }
      state->lastTime = now;
      if (telemetry::enabled() && gameLayer) {
        // Ground truth for tools/tune.py: the real engine position at `now`.
        telemetry::Sink::get().logTruthSample(
            now, this == gameLayer->m_player1 ? 0 : 1,
            static_cast<double>(this->getPositionX()),
            static_cast<double>(this->getPositionY()));
      }
      state->lastVel = CCPoint(static_cast<float>(this->getCurrentXVelocity()),
                               static_cast<float>(this->m_yVelocity));
      state->lastDt += dt;
      state->steps++;
    }
  }

  void spiderTestJumpInternal(bool dynamic) {
    if (g_softToggle) {
      PlayerObject::spiderTestJumpInternal(dynamic);
      return;
    }
    if (isFakePlayer(this)) {
      double yBefore = this->getPositionY();
      PlayerObject::spiderTestJumpInternal(dynamic);
      auto gameLayer = this->m_gameLayer;
      if (gameLayer && geode::cast::typeinfo_cast<PlayLayer *>(gameLayer)) {
        static_cast<MyBGL *>(gameLayer)->m_fields->m_teleportYOffset +=
            (this->getPositionY() - yBefore);
      }
    } else {
      PlayerObject::spiderTestJumpInternal(dynamic);
    }
  }
};

class $modify(MyPlayLayer, PlayLayer) {
  static void onModify(auto &self) {
    (void)self.setHookPriority("PlayLayer::init", Priority::VeryEarly);
    (void)self.setHookPriorityPre("PlayLayer::destroyPlayer",
                                  Priority::First - 100);
    (void)self.setHookPriority("PlayLayer::resetLevel", Priority::VeryEarly);
    (void)self.setHookPriority("PlayLayer::resetLevelFromStart",
                               Priority::VeryEarly);
    (void)self.setHookPriority("PlayLayer::delayedResetLevel",
                               Priority::VeryEarly);
    (void)self.setHookPriority("PlayLayer::fullReset", Priority::VeryEarly);
  }

  bool init(GJGameLevel *level, bool useReplay, bool dontCreateObjects) {
    return PlayLayer::init(level, useReplay, dontCreateObjects);
  }

  void resetExtrapolation() {
    auto myGL = static_cast<MyBGL *>(static_cast<GJBaseGameLayer *>(this));
    if (myGL) {
      myGL->m_fields->p1 = PlayerState();
      myGL->m_fields->p2 = PlayerState();
      myGL->m_fields->camTracker.reset();
    }
  }

  void destroyPlayer(PlayerObject *player, GameObject *object) override {
    if (g_softToggle) {
      PlayLayer::destroyPlayer(player, object);
      return;
    }
    auto myGL = static_cast<MyBGL *>(static_cast<GJBaseGameLayer *>(this));
    if (myGL && (player == myGL->m_fields->m_fakePlayer1 ||
                 player == myGL->m_fields->m_fakePlayer2)) {
      return;
    }
    PlayLayer::destroyPlayer(player, object);
  }

  void resetLevel() override {
    PlayLayer::resetLevel();
    if (!g_softToggle)
      resetExtrapolation();
  }
  void loadFromCheckpoint(CheckpointObject *object) {
    PlayLayer::loadFromCheckpoint(object);
    if (!g_softToggle)
      resetExtrapolation();
  }
  void resetLevelFromStart() {
    PlayLayer::resetLevelFromStart();
    if (!g_softToggle)
      resetExtrapolation();
  }
  void delayedResetLevel() {
    PlayLayer::delayedResetLevel();
    if (!g_softToggle)
      resetExtrapolation();
  }
  void fullReset() {
    PlayLayer::fullReset();
    if (!g_softToggle)
      resetExtrapolation();
  }
};

class $modify(MyRingObject, RingObject) {
  void spawnCircle() {
    if (g_softToggle) {
      RingObject::spawnCircle();
      return;
    }
    if (!g_extrapolating)
      RingObject::spawnCircle();
  }
};

class $modify(MyEnhancedGameObject, EnhancedGameObject) {
  void activatedByPlayer(PlayerObject *player) {
    if (g_softToggle) {
      EnhancedGameObject::activatedByPlayer(player);
      return;
    }
    if (isFakePlayer(player))
      phys::activateForTrajectory(reinterpret_cast<EffectGameObject *>(this),
                                  player);
    else
      EnhancedGameObject::activatedByPlayer(player);
  }
};

class $modify(MyGJGroundLayer, GJGroundLayer) {
  void fadeInGround(float duration) {
    if (!g_extrapolating)
      GJGroundLayer::fadeInGround(duration);
  }
  void fadeOutGround(float duration) {
    if (!g_extrapolating)
      GJGroundLayer::fadeOutGround(duration);
  }
};
