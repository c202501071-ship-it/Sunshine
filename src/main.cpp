#include <glad/glad.h>
#include <GLFW/glfw3.h>
#include <box2d/box2d.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <string>
#include <vector>

#include "core/glfw_context.h"
#include "core/input.h"
#include "core/window.h"
#include "draw.h"

namespace {
constexpr int kWindowWidth = 800;
constexpr int kWindowHeight = 600;

constexpr float kPixelsPerMeter = 32.0f;
constexpr float kGravity = 9.81f;
constexpr float kPi = 3.14159265f;

constexpr float kStepDt = 1.0f / 60.0f;
constexpr float kMaxFrameTime = 0.05f;
constexpr int kVelocityIterations = 8;
constexpr int kPositionIterations = 3;

constexpr float kGroundX = 12.5f;
constexpr float kGroundY = 1.0f;
constexpr float kGroundHalfWidth = 12.5f;
constexpr float kGroundHalfHeight = 0.5f;
constexpr float kGroundTop = kGroundY + kGroundHalfHeight;

constexpr float kPivotX = 3.0f;
constexpr float kPivotY = 2.5f;
constexpr float kBaseHalfWidth = 0.8f;
constexpr float kBaseHalfHeight = 0.5f;

constexpr float kBarrelLength = 1.5f;
constexpr float kBarrelHalfThickness = 0.25f;
constexpr float kMinAngle = 5.0f * kPi / 180.0f;
constexpr float kMaxAngle = 85.0f * kPi / 180.0f;
constexpr float kMuzzleSize = 8.0f;

constexpr float kMinPower = 20.0f;
constexpr float kMaxPower = 120.0f;
constexpr float kChargeRate = 50.0f;
constexpr float kBarX = 20.0f;
constexpr float kBarY = 580.0f;
constexpr float kBarWidth = 200.0f;
constexpr float kBarHeight = 16.0f;

constexpr float kBlockHalf = 0.4f;
constexpr float kTowerLeftX = 19.0f;
constexpr int kTowerColumns = 3;
constexpr int kTowerRows = 5;

constexpr float kLineThickness = 2.0f;
constexpr int kCircleSegments = 24;

constexpr float kBallRadius = 0.2f;
constexpr float kBallDensity = 3.0f;

constexpr float kWorldWidth = kWindowWidth / kPixelsPerMeter;
constexpr float kRemoveBelowY = -10.0f;
constexpr float kZoneSize = 500.0f;

constexpr float kBreakImpulse = 15.0f;

constexpr float kBlastRadius = 2.5f;
constexpr float kBlastImpulse = 10.0f;

// Collision categories. A fixture says what it is, and which categories it collides with.
constexpr uint16_t kCategoryGround = 0x0001;
constexpr uint16_t kCategoryBlock = 0x0002;
constexpr uint16_t kCategoryBall = 0x0004;
constexpr uint16_t kCategoryGhost = 0x0008;
constexpr uint16_t kCategoryZone = 0x0010;

constexpr float kPreviewStep = 0.02f;
constexpr int kPreviewDots = 100;
constexpr float kDotSize = 4.0f;

constexpr int kShots = 5;
constexpr float kAmmoX = 24.0f;
constexpr float kAmmoY = 24.0f;
constexpr float kAmmoSize = 14.0f;
constexpr float kAmmoStep = 24.0f;

enum class Kind { Block, Ball, Bomb };

enum class Ammo { Normal, Ghost, Bomb };

// Stored in a body's user data, so a callback can tell what a body is.
struct Entity {
    Kind kind;
    bool knocked;
};

struct Block {
    b2Body* body;
    Entity entity;
};

// Every ball points at this one shared entity.
Entity ballEntity = {Kind::Ball, false};
Entity bombEntity = {Kind::Bomb, false};

Entity* entityOf(const b2Body* body) {
    return reinterpret_cast<Entity*>(body->GetUserData().pointer);
}

const char* ammoName(Ammo ammo) {
    if (ammo == Ammo::Ghost) {
        return "ghost";
    }
    if (ammo == Ammo::Bomb) {
        return "bomb";
    }
    return "normal";
}

float metersToPixelsX(float xMeters) {
    return xMeters * kPixelsPerMeter;
}

float metersToPixelsY(float yMeters) {
    return kWindowHeight - yMeters * kPixelsPerMeter;
}

float pixelsToMetersX(float xPixels) {
    return xPixels / kPixelsPerMeter;
}

float pixelsToMetersY(float yPixels) {
    return (kWindowHeight - yPixels) / kPixelsPerMeter;
}

void drawBoxBody(const b2Body* body, float halfWidth, float halfHeight, float r, float g,
                 float b) {
    b2Vec2 position = body->GetPosition();
    gfx::drawBox(metersToPixelsX(position.x), metersToPixelsY(position.y),
                 halfWidth * 2.0f * kPixelsPerMeter, halfHeight * 2.0f * kPixelsPerMeter,
                 -body->GetAngle(), r, g, b);
}

b2Body* createStaticBox(b2World& world, float x, float y, float halfWidth, float halfHeight) {
    b2BodyDef bodyDef;
    bodyDef.position.Set(x, y);
    b2Body* body = world.CreateBody(&bodyDef);

    b2PolygonShape shape;
    shape.SetAsBox(halfWidth, halfHeight);

    b2FixtureDef fixtureDef;
    fixtureDef.shape = &shape;
    fixtureDef.friction = 0.6f;
    fixtureDef.filter.categoryBits = kCategoryGround;
    body->CreateFixture(&fixtureDef);

    return body;
}

void addZone(b2Body* body, float centerX, float centerY, float halfWidth, float halfHeight) {
    b2PolygonShape shape;
    shape.SetAsBox(halfWidth, halfHeight, b2Vec2(centerX, centerY), 0.0f);

    b2FixtureDef fixtureDef;
    fixtureDef.shape = &shape;
    fixtureDef.isSensor = true;
    fixtureDef.filter.categoryBits = kCategoryZone;
    body->CreateFixture(&fixtureDef);
}

// Three big sensor boxes around the play area: left, right and below.
// Anything that touches one has left the world.
void createKillZone(b2World& world) {
    b2BodyDef bodyDef;
    b2Body* body = world.CreateBody(&bodyDef);
    addZone(body, -kZoneSize, kZoneSize, kZoneSize, kZoneSize * 1.2f);
    addZone(body, kWorldWidth + kZoneSize, kZoneSize, kZoneSize, kZoneSize * 1.2f);
    addZone(body, kWorldWidth * 0.5f, kRemoveBelowY - kZoneSize, kZoneSize, kZoneSize);
}

b2Vec2 muzzlePoint(float angle) {
    return b2Vec2(kPivotX + kBarrelLength * std::cos(angle),
                  kPivotY + kBarrelLength * std::sin(angle));
}

void drawBarrel(float angle) {
    gfx::drawBox(metersToPixelsX(kPivotX + 0.5f * kBarrelLength * std::cos(angle)),
                 metersToPixelsY(kPivotY + 0.5f * kBarrelLength * std::sin(angle)),
                 kBarrelLength * kPixelsPerMeter, kBarrelHalfThickness * 2.0f * kPixelsPerMeter,
                 -angle, 0.6f, 0.6f, 0.7f);
}

void drawMuzzle(float angle) {
    b2Vec2 muzzle = muzzlePoint(angle);
    gfx::drawBox(metersToPixelsX(muzzle.x), metersToPixelsY(muzzle.y), kMuzzleSize, kMuzzleSize,
                 0.0f, 1.0f, 0.9f, 0.3f);
}

void drawPowerBar(float power) {
    float fraction = (power - kMinPower) / (kMaxPower - kMinPower);
    gfx::drawBox(kBarX + kBarWidth * 0.5f, kBarY, kBarWidth, kBarHeight, 0.0f, 0.25f, 0.25f,
                 0.3f);
    gfx::drawBox(kBarX + kBarWidth * fraction * 0.5f, kBarY, kBarWidth * fraction, kBarHeight,
                 0.0f, 0.31f, 0.76f, 0.97f);
}

void buildTower(b2World& world, std::vector<Block>& blocks) {
    // Reserve first, so the entity addresses stored in user data never move.
    blocks.reserve(kTowerColumns * kTowerRows);
    for (int column = 0; column < kTowerColumns; ++column) {
        for (int row = 0; row < kTowerRows; ++row) {
            b2BodyDef bodyDef;
            bodyDef.type = b2_dynamicBody;
            bodyDef.position.Set(kTowerLeftX + (column + 0.5f) * 2.0f * kBlockHalf,
                                 kGroundTop + (row + 0.5f) * 2.0f * kBlockHalf);
            b2Body* body = world.CreateBody(&bodyDef);

            b2PolygonShape shape;
            shape.SetAsBox(kBlockHalf, kBlockHalf);

            b2FixtureDef fixtureDef;
            fixtureDef.shape = &shape;
            fixtureDef.density = 1.0f;
            fixtureDef.friction = 0.6f;
            fixtureDef.restitution = 0.0f;
            fixtureDef.filter.categoryBits = kCategoryBlock;
            body->CreateFixture(&fixtureDef);

            blocks.push_back({body, {Kind::Block, false}});
            body->GetUserData().pointer = reinterpret_cast<uintptr_t>(&blocks.back().entity);
        }
    }
}

// A line is a thin box laid between two points.
void drawLine(b2Vec2 start, b2Vec2 end, float r, float g, float b) {
    float x1 = metersToPixelsX(start.x);
    float y1 = metersToPixelsY(start.y);
    float x2 = metersToPixelsX(end.x);
    float y2 = metersToPixelsY(end.y);
    float dx = x2 - x1;
    float dy = y2 - y1;
    gfx::drawBox((x1 + x2) * 0.5f, (y1 + y2) * 0.5f, std::sqrt(dx * dx + dy * dy) + kLineThickness,
                 kLineThickness, std::atan2(dy, dx), r, g, b);
}

void drawCircle(b2Vec2 center, float radius, float r, float g, float b) {
    for (int i = 0; i < kCircleSegments; ++i) {
        float a1 = 2.0f * kPi * i / kCircleSegments;
        float a2 = 2.0f * kPi * (i + 1) / kCircleSegments;
        drawLine(b2Vec2(center.x + radius * std::cos(a1), center.y + radius * std::sin(a1)),
                 b2Vec2(center.x + radius * std::cos(a2), center.y + radius * std::sin(a2)), r, g,
                 b);
    }
}

b2Body* createBall(b2World& world, b2Vec2 position, Ammo ammo) {
    b2BodyDef bodyDef;
    bodyDef.type = b2_dynamicBody;
    bodyDef.position = position;
    // Without this, a fast ball can jump over a thin body in one step.
    bodyDef.bullet = true;
    // Box2D has no rolling friction. Without this the ball rolls forever and never sleeps.
    bodyDef.angularDamping = 5.0f;
    Entity* entity = ammo == Ammo::Bomb ? &bombEntity : &ballEntity;
    bodyDef.userData.pointer = reinterpret_cast<uintptr_t>(entity);
    b2Body* body = world.CreateBody(&bodyDef);

    b2CircleShape shape;
    shape.m_radius = kBallRadius;

    b2FixtureDef fixtureDef;
    fixtureDef.shape = &shape;
    fixtureDef.density = kBallDensity;
    fixtureDef.friction = 0.4f;
    fixtureDef.restitution = 0.2f;
    if (ammo == Ammo::Ghost) {
        // A ghost ball collides with the ground, and still touches the zone to be removed.
        fixtureDef.filter.categoryBits = kCategoryGhost;
        fixtureDef.filter.maskBits = kCategoryGround | kCategoryZone;
    } else {
        fixtureDef.filter.categoryBits = kCategoryBall;
    }
    body->CreateFixture(&fixtureDef);

    return body;
}

void drawBall(const b2Body* ball) {
    if (ball->GetFixtureList()->GetFilterData().categoryBits == kCategoryGhost) {
        drawCircle(ball->GetPosition(), kBallRadius, 0.6f, 0.8f, 1.0f);
    } else if (entityOf(ball)->kind == Kind::Bomb) {
        drawCircle(ball->GetPosition(), kBallRadius, 1.0f, 0.8f, 0.2f);
    } else {
        drawCircle(ball->GetPosition(), kBallRadius, 1.0f, 0.4f, 0.4f);
    }
}

void drawDot(b2Vec2 point) {
    gfx::drawBox(metersToPixelsX(point.x), metersToPixelsY(point.y), kDotSize, kDotSize, 0.0f,
                 1.0f, 1.0f, 1.0f);
}

// What the arc preview stops at. The ghost ball does not stop at blocks.
uint16_t previewMask(Ammo ammo) {
    if (ammo == Ammo::Ghost) {
        return kCategoryGround;
    }
    return kCategoryGround | kCategoryBlock;
}

// Reports the closest fixture in the mask along a ray.
class PreviewRay : public b2RayCastCallback {
public:
    explicit PreviewRay(uint16_t mask) : mask_(mask) {}

    bool hit = false;
    b2Vec2 point = b2Vec2_zero;

    float ReportFixture(b2Fixture* fixture, const b2Vec2& hitPoint, const b2Vec2&,
                        float fraction) override {
        // The ray passes through anything that is not in the mask.
        if ((fixture->GetFilterData().categoryBits & mask_) == 0) {
            return -1.0f;
        }
        hit = true;
        point = hitPoint;
        // Shorten the ray to this hit, so only a closer fixture is reported next.
        return fraction;
    }

private:
    uint16_t mask_;
};

void drawArcPreview(const b2World& world, float angle, float power, uint16_t mask) {
    b2Vec2 start = muzzlePoint(angle);
    float vx = power * std::cos(angle);
    float vy = power * std::sin(angle);
    b2Vec2 previous = start;
    for (int i = 1; i <= kPreviewDots; ++i) {
        float t = i * kPreviewStep;
        b2Vec2 next(start.x + vx * t, start.y + vy * t - 0.5f * kGravity * t * t);
        if (next.x > kWorldWidth) {
            break;
        }
        // Each dot is the end of a short ray from the last dot. The first hit ends the arc.
        PreviewRay ray(mask);
        world.RayCast(&ray, previous, next);
        if (ray.hit) {
            drawDot(ray.point);
            break;
        }
        drawDot(next);
        previous = next;
    }
}

bool isSettled(const b2World& world) {
    for (const b2Body* body = world.GetBodyList(); body; body = body->GetNext()) {
        if (body->GetType() == b2_dynamicBody && body->IsAwake()) {
            return false;
        }
    }
    return true;
}

// A hit is a ball touching a block. Any other pair is ignored.
bool isHit(const Entity* ball, const Entity* block) {
    return ball && block && ball->kind == Kind::Ball && block->kind == Kind::Block;
}

// A knocked block passes the knock on to a block it touches, so a falling tower still counts.
bool isChain(const Entity* from, const Entity* to) {
    return from && to && from->kind == Kind::Block && to->kind == Kind::Block && from->knocked;
}

class ContactListener : public b2ContactListener {
public:
    ContactListener(std::vector<b2Body*>& destroyQueue, std::vector<b2Body*>& blastQueue)
        : destroyQueue_(destroyQueue), blastQueue_(blastQueue) {}

    void BeginContact(b2Contact* contact) override {
        b2Fixture* fixtureA = contact->GetFixtureA();
        b2Fixture* fixtureB = contact->GetFixtureB();

        // A sensor only reports overlaps. Whatever touched it has left the world.
        if (fixtureA->IsSensor()) {
            destroyQueue_.push_back(fixtureB->GetBody());
            return;
        }
        if (fixtureB->IsSensor()) {
            destroyQueue_.push_back(fixtureA->GetBody());
            return;
        }

        Entity* a = entityOf(fixtureA->GetBody());
        Entity* b = entityOf(fixtureB->GetBody());
        bool knockA = isHit(b, a) || isChain(b, a);
        bool knockB = isHit(a, b) || isChain(a, b);
        if (knockA) {
            a->knocked = true;
        }
        if (knockB) {
            b->knocked = true;
        }

        // A bomb explodes the first time it touches anything solid.
        if (a && a->kind == Kind::Bomb) {
            blastQueue_.push_back(fixtureA->GetBody());
        }
        if (b && b->kind == Kind::Bomb) {
            blastQueue_.push_back(fixtureB->GetBody());
        }
    }

    // Runs after the solver. The impulse says how hard the two bodies pushed on each other.
    void PostSolve(b2Contact* contact, const b2ContactImpulse* impulse) override {
        float strongest = 0.0f;
        for (int i = 0; i < impulse->count; ++i) {
            strongest = std::max(strongest, impulse->normalImpulses[i]);
        }
        if (strongest < kBreakImpulse) {
            return;
        }

        b2Body* bodyA = contact->GetFixtureA()->GetBody();
        b2Body* bodyB = contact->GetFixtureB()->GetBody();
        if (isHit(entityOf(bodyA), entityOf(bodyB))) {
            destroyQueue_.push_back(bodyB);
        }
        if (isHit(entityOf(bodyB), entityOf(bodyA))) {
            destroyQueue_.push_back(bodyA);
        }
    }

private:
    std::vector<b2Body*>& destroyQueue_;
    std::vector<b2Body*>& blastQueue_;
};

// Collects the blocks whose box overlaps the query area.
class BlastQuery : public b2QueryCallback {
public:
    std::vector<b2Body*> blocks;

    bool ReportFixture(b2Fixture* fixture) override {
        b2Body* body = fixture->GetBody();
        Entity* entity = entityOf(body);
        if (entity && entity->kind == Kind::Block) {
            blocks.push_back(body);
        }
        // Returning true keeps the query going.
        return true;
    }
};

// Pushes every block within kBlastRadius away from the center. Closer blocks get more.
void applyBlast(const b2World& world, b2Vec2 center) {
    b2AABB area;
    area.lowerBound = b2Vec2(center.x - kBlastRadius, center.y - kBlastRadius);
    area.upperBound = b2Vec2(center.x + kBlastRadius, center.y + kBlastRadius);

    BlastQuery query;
    world.QueryAABB(&query, area);

    for (b2Body* body : query.blocks) {
        // The query area is a square. Keep only what is inside the circle.
        b2Vec2 offset = body->GetPosition() - center;
        float distance = offset.Length();
        if (distance > kBlastRadius) {
            continue;
        }
        b2Vec2 direction = b2Vec2(0.0f, 1.0f);
        if (distance > 0.0001f) {
            direction = (1.0f / distance) * offset;
        }
        float strength = kBlastImpulse * (1.0f - distance / kBlastRadius);
        body->ApplyLinearImpulseToCenter(strength * direction, true);
        entityOf(body)->knocked = true;
    }
}

// Blasts at each bomb that touched something, then queues the bomb for removal.
void explodeBombs(const b2World& world, std::vector<b2Body*>& blastQueue,
                  std::vector<b2Body*>& destroyQueue) {
    std::sort(blastQueue.begin(), blastQueue.end());
    blastQueue.erase(std::unique(blastQueue.begin(), blastQueue.end()), blastQueue.end());

    for (b2Body* bomb : blastQueue) {
        applyBlast(world, bomb->GetPosition());
        destroyQueue.push_back(bomb);
    }
    blastQueue.clear();
}

// A body cannot be destroyed while the world is stepping, so the listener only queues it.
// A block that leaves the world counts as knocked.
void destroyQueued(b2World& world, std::vector<b2Body*>& queue, std::vector<Block>& blocks,
                   std::vector<b2Body*>& balls) {
    // A body can be queued more than once in a frame.
    std::sort(queue.begin(), queue.end());
    queue.erase(std::unique(queue.begin(), queue.end()), queue.end());

    for (b2Body* body : queue) {
        for (Block& block : blocks) {
            if (block.body == body) {
                block.body = nullptr;
                block.entity.knocked = true;
            }
        }
        balls.erase(std::remove(balls.begin(), balls.end(), body), balls.end());
        world.DestroyBody(body);
    }
    queue.clear();
}
}  // namespace

int main() {
    try {
        gfx::GlfwContext glfw;
        glfwWindowHint(GLFW_RESIZABLE, GLFW_FALSE);
        gfx::Window window({.width = kWindowWidth, .height = kWindowHeight, .title = "Box2D"});
        gfx::initDraw(kWindowWidth, kWindowHeight);

        std::vector<b2Body*> destroyQueue;
        std::vector<b2Body*> blastQueue;
        ContactListener listener(destroyQueue, blastQueue);
        b2World world(b2Vec2(0.0f, -kGravity));
        world.SetContactListener(&listener);

        createKillZone(world);

        b2Body* ground =
            createStaticBox(world, kGroundX, kGroundY, kGroundHalfWidth, kGroundHalfHeight);
        b2Body* base = createStaticBox(world, kPivotX, kPivotY - kBaseHalfHeight, kBaseHalfWidth,
                                       kBaseHalfHeight);

        std::vector<Block> blocks;
        buildTower(world, blocks);

        std::vector<b2Body*> balls;

        glClearColor(0.2f, 0.3f, 0.3f, 1.0f);

        float power = kMinPower;
        bool charging = false;
        int shotsLeft = kShots;
        bool gameOver = false;
        Ammo ammo = Ammo::Normal;
        bool rWasDown = false;
        std::string lastTitle;

        double previousTime = glfwGetTime();
        float accumulator = 0.0f;

        while (!window.shouldClose()) {
            gfx::processInput(window);

            double now = glfwGetTime();
            float frameTime = std::min(static_cast<float>(now - previousTime), kMaxFrameTime);
            previousTime = now;

            bool rDown = window.isKeyPressed(GLFW_KEY_R);
            if (rDown && !rWasDown) {
                for (const Block& block : blocks) {
                    if (block.body) {
                        world.DestroyBody(block.body);
                    }
                }
                blocks.clear();
                buildTower(world, blocks);
                for (b2Body* ball : balls) {
                    world.DestroyBody(ball);
                }
                balls.clear();
                shotsLeft = kShots;
                gameOver = false;
                charging = false;
                power = kMinPower;
                ammo = Ammo::Normal;
                blastQueue.clear();
            }
            rWasDown = rDown;

            if (window.isKeyPressed(GLFW_KEY_1)) {
                ammo = Ammo::Normal;
            }
            if (window.isKeyPressed(GLFW_KEY_2)) {
                ammo = Ammo::Ghost;
            }
            if (window.isKeyPressed(GLFW_KEY_3)) {
                ammo = Ammo::Bomb;
            }

            double mouseX = 0.0, mouseY = 0.0;
            window.getCursorPosition(mouseX, mouseY);
            float dx = pixelsToMetersX(static_cast<float>(mouseX)) - kPivotX;
            float dy = pixelsToMetersY(static_cast<float>(mouseY)) - kPivotY;
            float aimAngle = std::clamp(std::atan2(dy, dx), kMinAngle, kMaxAngle);

            bool mouseDown = window.isMouseButtonPressed(GLFW_MOUSE_BUTTON_LEFT);
            if (mouseDown && shotsLeft > 0 && !gameOver) {
                charging = true;
                power = std::min(power + kChargeRate * frameTime, kMaxPower);
            } else if (charging && !mouseDown) {
                b2Body* ball = createBall(world, muzzlePoint(aimAngle), ammo);
                float impulse = ball->GetMass() * power;
                ball->ApplyLinearImpulseToCenter(
                    b2Vec2(impulse * std::cos(aimAngle), impulse * std::sin(aimAngle)), true);
                balls.push_back(ball);
                --shotsLeft;
                charging = false;
                power = kMinPower;
            }

            accumulator += frameTime;
            while (accumulator >= kStepDt) {
                world.Step(kStepDt, kVelocityIterations, kPositionIterations);
                accumulator -= kStepDt;
            }

            explodeBombs(world, blastQueue, destroyQueue);
            destroyQueued(world, destroyQueue, blocks, balls);

            int knockedCount = 0;
            for (const Block& block : blocks) {
                if (block.entity.knocked) {
                    ++knockedCount;
                }
            }

            bool won = knockedCount == static_cast<int>(blocks.size());
            bool lost = !won && shotsLeft == 0 && isSettled(world);
            gameOver = won || lost;
            if (gameOver) {
                charging = false;
                power = kMinPower;
            }

            std::string title = std::string("Cannon | shots: ") + std::to_string(shotsLeft) +
                                " | knocked: " + std::to_string(knockedCount) + "/" +
                                std::to_string(blocks.size()) + " | ammo: " + ammoName(ammo);
            if (won) {
                title += " | WIN";
            } else if (lost) {
                title += " | LOSE";
            }
            if (title != lastTitle) {
                glfwSetWindowTitle(glfwGetCurrentContext(), title.c_str());
                lastTitle = title;
            }

            glClear(GL_COLOR_BUFFER_BIT);

            drawBoxBody(ground, kGroundHalfWidth, kGroundHalfHeight, 0.35f, 0.35f, 0.4f);
            drawBoxBody(base, kBaseHalfWidth, kBaseHalfHeight, 0.35f, 0.35f, 0.4f);
            drawBarrel(aimAngle);
            drawMuzzle(aimAngle);
            drawPowerBar(power);
            drawArcPreview(world, aimAngle, power, previewMask(ammo));
            for (int i = 0; i < shotsLeft; ++i) {
                gfx::drawBox(kAmmoX + i * kAmmoStep, kAmmoY, kAmmoSize, kAmmoSize, 0.0f, 1.0f,
                             0.4f, 0.4f);
            }
            for (const Block& block : blocks) {
                if (!block.body) {
                    continue;
                }
                float r = 1.0f, g = 0.6f, b = 0.2f;
                if (block.entity.knocked) {
                    r = 0.4f;
                    g = 0.9f;
                    b = 0.5f;
                } else if (!block.body->IsAwake()) {
                    r = 0.55f;
                    g = 0.33f;
                    b = 0.12f;
                }
                drawBoxBody(block.body, kBlockHalf, kBlockHalf, r, g, b);
            }
            for (const b2Body* ball : balls) {
                drawBall(ball);
            }

            window.swapBuffers();
            window.pollEvents();
        }

        gfx::shutdownDraw();
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}
