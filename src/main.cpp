#include <glad/glad.h>
#include <GLFW/glfw3.h>
#include <box2d/box2d.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <exception>
#include <iostream>

#include "core/glfw_context.h"
#include "core/input.h"
#include "core/window.h"
#include "draw.h"

namespace {

constexpr int kWindowWidth = 800;
constexpr int kWindowHeight = 600;
constexpr float kPixelsPerMeter = 32.0f;
constexpr float kStepSeconds = 1.0f / 60.0f;
constexpr float kLensHalfWidth = 0.9f;
constexpr float kLensHalfHeight = 0.16f;
constexpr float kLensMotorSpeed = 2.5f;

b2Vec2 screenToWorld(double x, double y) {
    return b2Vec2(static_cast<float>(x) / kPixelsPerMeter,
                  (kWindowHeight - static_cast<float>(y)) / kPixelsPerMeter);
}

void drawBody(const b2Body* body, float halfWidth, float halfHeight, float r, float g, float b) {
    const b2Vec2 position = body->GetPosition();
    gfx::drawBox(position.x * kPixelsPerMeter,
                 kWindowHeight - position.y * kPixelsPerMeter,
                 halfWidth * 2.0f * kPixelsPerMeter,
                 halfHeight * 2.0f * kPixelsPerMeter, -body->GetAngle(), r, g, b);
}

}  // namespace

int main() {
    try {
        gfx::GlfwContext glfw;
        glfwWindowHint(GLFW_RESIZABLE, GLFW_FALSE);
        gfx::Window window({.width = kWindowWidth,
                           .height = kWindowHeight,
                           .title = "SUNSHINE | Drag the lens to the pedestal; A/D rotate"});
        gfx::initDraw(kWindowWidth, kWindowHeight);

        b2World world(b2Vec2(0.0f, -9.81f));

        // The ground and pedestal are static fixtures that give the lens a physical place to rest.
        b2BodyDef groundDef;
        groundDef.position.Set(12.5f, 0.25f);
        b2Body* ground = world.CreateBody(&groundDef);
        b2PolygonShape groundShape;
        groundShape.SetAsBox(12.5f, 0.25f);
        ground->CreateFixture(&groundShape, 0.0f);

        // The pedestal's wide foot and upright stem meet directly below the lens pivot.
        const b2Vec2 pedestalAnchor(12.5f, 2.13f);
        b2BodyDef pedestalBaseDef;
        pedestalBaseDef.position.Set(12.5f, 0.68f);
        b2Body* pedestalBase = world.CreateBody(&pedestalBaseDef);
        b2PolygonShape pedestalBaseShape;
        pedestalBaseShape.SetAsBox(0.75f, 0.18f);
        pedestalBase->CreateFixture(&pedestalBaseShape, 0.0f);

        b2BodyDef pedestalStemDef;
        pedestalStemDef.position.Set(12.5f, 1.48f);
        b2Body* pedestalStem = world.CreateBody(&pedestalStemDef);
        b2PolygonShape pedestalStemShape;
        pedestalStemShape.SetAsBox(0.13f, 0.65f);
        b2FixtureDef pedestalStemFixtureDef;
        pedestalStemFixtureDef.shape = &pedestalStemShape;
        pedestalStemFixtureDef.friction = 0.7f;
        pedestalStemFixtureDef.filter.groupIndex = -1;
        pedestalStem->CreateFixture(&pedestalStemFixtureDef);

        // The lens stays dynamic so gravity, contact, and its joints are handled by Box2D.
        b2BodyDef lensDef;
        lensDef.type = b2_dynamicBody;
        lensDef.position.Set(5.0f, 3.0f);
        lensDef.angularDamping = 1.5f;
        b2Body* lens = world.CreateBody(&lensDef);
        b2PolygonShape lensShape;
        lensShape.SetAsBox(kLensHalfWidth, kLensHalfHeight);
        b2FixtureDef lensFixtureDef;
        lensFixtureDef.shape = &lensShape;
        lensFixtureDef.density = 1.0f;
        lensFixtureDef.friction = 0.5f;
        lensFixtureDef.filter.groupIndex = -1;
        b2Fixture* lensFixture = lens->CreateFixture(&lensFixtureDef);

        b2BodyDef jointAnchorDef;
        b2Body* jointAnchor = world.CreateBody(&jointAnchorDef);
        b2RevoluteJoint* lensJoint = nullptr;
        b2MouseJoint* dragJoint = nullptr;

        // The stem anchors the lens at its tip; with no joint limits it can rotate continuously.
        auto attachLensToPedestal = [&] {
            b2RevoluteJointDef jointDef;
            jointDef.Initialize(pedestalStem, lens, pedestalAnchor);
            jointDef.enableMotor = true;
            jointDef.maxMotorTorque = 20.0f;
            lensJoint = static_cast<b2RevoluteJoint*>(world.CreateJoint(&jointDef));
        };

        glClearColor(0.72f, 0.84f, 0.75f, 1.0f);
        double previousTime = glfwGetTime();
        float accumulator = 0.0f;
        bool mouseWasDown = false;

        while (!window.shouldClose()) {
            gfx::processInput(window);

            const double now = glfwGetTime();
            const float frameTime = std::min(static_cast<float>(now - previousTime), 0.05f);
            previousTime = now;

            double mouseX = 0.0;
            double mouseY = 0.0;
            window.getCursorPosition(mouseX, mouseY);
            const b2Vec2 cursor = screenToWorld(mouseX, mouseY);
            const bool mouseDown = window.isMouseButtonPressed(GLFW_MOUSE_BUTTON_LEFT);

            // A mouse joint lets the player carry the lens without bypassing Box2D physics.
            if (mouseDown && !mouseWasDown && lensFixture->TestPoint(cursor)) {
                if (lensJoint) {
                    world.DestroyJoint(lensJoint);
                    lensJoint = nullptr;
                }

                b2MouseJointDef dragDef;
                dragDef.bodyA = jointAnchor;
                dragDef.bodyB = lens;
                dragDef.target = cursor;
                dragDef.maxForce = 1000.0f * lens->GetMass();
                b2LinearStiffness(dragDef.stiffness, dragDef.damping, 5.0f, 0.7f,
                                  dragDef.bodyA, dragDef.bodyB);
                dragJoint = static_cast<b2MouseJoint*>(world.CreateJoint(&dragDef));
            }

            if (mouseDown && dragJoint) {
                dragJoint->SetTarget(cursor);
            } else if (!mouseDown && mouseWasDown && dragJoint) {
                world.DestroyJoint(dragJoint);
                dragJoint = nullptr;

                // Releasing close to the stand places the lens on its physics-driven pivot.
                if ((lens->GetPosition() - pedestalAnchor).Length() < 1.0f) {
                    const float angle = lens->GetAngle();
                    lens->SetTransform(pedestalAnchor, angle);
                    lens->SetLinearVelocity(b2Vec2_zero);
                    lens->SetAngularVelocity(0.0f);
                    attachLensToPedestal();
                }
            }
            mouseWasDown = mouseDown;

            if (lensJoint) {
                const bool rotateLeft = window.isKeyPressed(GLFW_KEY_A) ||
                                        window.isKeyPressed(GLFW_KEY_LEFT);
                const bool rotateRight = window.isKeyPressed(GLFW_KEY_D) ||
                                         window.isKeyPressed(GLFW_KEY_RIGHT);
                const float direction = static_cast<float>(rotateLeft) -
                                        static_cast<float>(rotateRight);
                lensJoint->SetMotorSpeed(direction * kLensMotorSpeed);
            }

            accumulator += frameTime;
            while (accumulator >= kStepSeconds) {
                world.Step(kStepSeconds, 8, 3);
                accumulator -= kStepSeconds;
            }

            glClear(GL_COLOR_BUFFER_BIT);
            drawBody(ground, 12.5f, 0.25f, 0.35f, 0.48f, 0.30f);
            drawBody(pedestalBase, 0.75f, 0.18f, 0.48f, 0.34f, 0.20f);
            drawBody(pedestalStem, 0.13f, 0.65f, 0.48f, 0.34f, 0.20f);
            drawBody(lens, kLensHalfWidth, kLensHalfHeight,
                     dragJoint ? 1.0f : 0.25f, dragJoint ? 0.75f : 0.8f, 0.95f);
            gfx::drawBox(pedestalAnchor.x * kPixelsPerMeter,
                         kWindowHeight - pedestalAnchor.y * kPixelsPerMeter,
                         8.0f, 8.0f, 0.0f, 1.0f, 0.82f, 0.25f);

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
