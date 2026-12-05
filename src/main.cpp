#include "raylib.h"
#include "raymath.h"   // Vector2 math + C++ operators (+, -, *, +=)
#include <vector>
#include <memory>      // std::shared_ptr
#include <cmath>

// ---------------- Screen settings ----------------
const int SCREEN_W = 1280;
const int SCREEN_H = 720;

// World -> screen conversion
// World: units, y goes UP. Screen: pixels, y goes DOWN.
const float PX_PER_UNIT = 60.0f;
const float ORIGIN_X = 80.0f;   // screen x of world x = 0
const float ORIGIN_Y = 640.0f;  // screen y of world y = 0

// Right side panel (sliders + numbers)
const int PANEL_X = 870;

// How long the drawn vectors are
const float FORCE_SCALE = 0.04f;     // world units per Newton
const float VELOCITY_SCALE = 0.4f;   // world units per (unit / second)

Vector2 WorldToScreen(Vector2 p)
{
    return { ORIGIN_X + p.x * PX_PER_UNIT, ORIGIN_Y - p.y * PX_PER_UNIT };
}

Vector2 ScreenToWorld(Vector2 s)
{
    return { (s.x - ORIGIN_X) / PX_PER_UNIT, (ORIGIN_Y - s.y) / PX_PER_UNIT };
}

// Turn an angle (degrees) + length into a vector
Vector2 VectorFromAngle(float angleDeg, float length)
{
    float rad = angleDeg * DEG2RAD;
    return { cosf(rad) * length, sinf(rad) * length };
}

float Sign(float x)
{
    return (x > 0.0f) ? 1.0f : ((x < 0.0f) ? -1.0f : 0.0f);
}

// =====================================================
// Physics shapes: the shape + dimensions of a body
// =====================================================
enum class ShapeType
{
    Sphere,
    Halfspace
};

class PhysicsShape
{
public:
    virtual ~PhysicsShape() = default;
    virtual ShapeType GetType() const = 0;
};

// Sphere: every point closer than "radius" to the body's position.
// In this 2D view a sphere is drawn as a circle - the math is the same.
class Sphere : public PhysicsShape
{
public:
    float radius = 0.5f;   // units

    explicit Sphere(float r) : radius(r) {}

    ShapeType GetType() const override { return ShapeType::Sphere; }
};

// Halfspace: an infinite plane through the body's position,
// plus EVERYTHING behind it (the side opposite to the normal).
// In 2D the plane is a line and the halfspace is half of the screen.
class Halfspace : public PhysicsShape
{
public:
    float angleDeg = 0.0f;   // tilt of the surface: 0 = flat floor, 30 = rises to the right

    explicit Halfspace(float angle) : angleDeg(angle) {}

    ShapeType GetType() const override { return ShapeType::Halfspace; }

    // Unit normal: points OUT of the solid side.
    // angle 0 -> (0, 1) = straight up
    Vector2 GetNormal() const
    {
        float rad = angleDeg * DEG2RAD;
        return { -sinf(rad), cosf(rad) };
    }

    // Direction along the surface (perpendicular to the normal), points "uphill" for angle > 0
    Vector2 GetTangent() const
    {
        float rad = angleDeg * DEG2RAD;
        return { cosf(rad), sinf(rad) };
    }
};

// =====================================================
// PhysicsBody: one object in the simulation
// =====================================================
class PhysicsBody
{
public:
    Vector2 position = { 0.0f, 0.0f };   // units (for a halfspace: a point on its plane)
    Vector2 velocity = { 0.0f, 0.0f };   // units per second
    float drag = 0.0f;                   // stored, not used yet (no air resistance)
    float mass = 1.0f;                   // kg
    float kFriction = 0.0f;              // coefficient of kinetic friction against the ground (mu)

    std::shared_ptr<PhysicsShape> shape; // shape + dimensions for collision

    bool active = true;                  // false = left the world, stops updating
    bool isFixed = false;                // true = static, never moved by forces or collisions
    bool isOverlapping = false;          // set by the collision system every frame

    Color color = DARKBLUE;
    const char* name = "";
    float startAlongGround = 0.0f;       // where it starts, measured along the ground from its point
    std::vector<Vector2> trail;          // recent positions, only for drawing

    // ---- Forces of this frame (Newtons). Saved so they can be drawn and printed. ----
    Vector2 forceGravity  = { 0.0f, 0.0f };   // m * g
    Vector2 forceNormal   = { 0.0f, 0.0f };   // ground pushing back, along the ground normal
    Vector2 forceFriction = { 0.0f, 0.0f };   // along the ground, against the motion
    Vector2 forceNet      = { 0.0f, 0.0f };   // sum of the three
    Vector2 acceleration  = { 0.0f, 0.0f };   // forceNet / mass

    // ---- Ground contact info of this frame ----
    bool onGround = false;
    Vector2 groundTangent = { 1.0f, 0.0f };
    float inPlaneForce = 0.0f;           // gravity + normal, measured along the ground (signed)
    float maxFriction = 0.0f;            // mu * |N|

    PhysicsBody(Vector2 startPos, Vector2 startVel, std::shared_ptr<PhysicsShape> s, Color c)
        : position(startPos), velocity(startVel), shape(s), color(c)
    {
    }

    // 0 = cannot be pushed (fixed)
    float GetInverseMass() const
    {
        if (isFixed || mass <= 0.0f) return 0.0f;
        return 1.0f / mass;
    }

    bool IsSphere() const    { return shape && shape->GetType() == ShapeType::Sphere; }
    bool IsHalfspace() const { return shape && shape->GetType() == ShapeType::Halfspace; }

    Sphere* AsSphere() const       { return IsSphere() ? static_cast<Sphere*>(shape.get()) : nullptr; }
    Halfspace* AsHalfspace() const { return IsHalfspace() ? static_cast<Halfspace*>(shape.get()) : nullptr; }
};

// =====================================================
// Contact: result of one collision test
// =====================================================
struct Contact
{
    bool hit = false;
    Vector2 normal = { 0.0f, 1.0f };  // unit vector pointing from body A towards body B
    float penetration = 0.0f;         // how deep they overlap, in units
};

// =====================================================
// CollisionSystem: overlap tests + collision response
// =====================================================
class CollisionSystem
{
public:
    // Sphere vs Sphere:
    // overlap when distance between centers < sum of radii
    static Contact SphereSphere(Vector2 posA, float radiusA, Vector2 posB, float radiusB)
    {
        Contact c;
        Vector2 diff = posB - posA;
        float distanceSq = diff.x * diff.x + diff.y * diff.y;
        float radiusSum = radiusA + radiusB;

        if (distanceSq >= radiusSum * radiusSum) return c;   // no overlap

        float distance = sqrtf(distanceSq);
        c.hit = true;
        c.penetration = radiusSum - distance;
        // Same center -> any direction works, push straight up
        c.normal = (distance > 0.0001f) ? diff * (1.0f / distance) : Vector2{ 0.0f, 1.0f };
        return c;
    }

    // Sphere (A) vs Halfspace (B):
    // signed distance from the plane to the sphere center = dot(center - planePoint, normal)
    // overlap when that distance < radius (negative = center is inside the solid side)
    static Contact SphereHalfspace(Vector2 spherePos, float radius, Vector2 planePoint, Vector2 planeNormal)
    {
        Contact c;
        float distance = Vector2DotProduct(spherePos - planePoint, planeNormal);

        if (distance >= radius) return c;   // fully in front of the plane

        c.hit = true;
        c.penetration = radius - distance;
        c.normal = planeNormal * -1.0f;     // from the sphere (A) into the halfspace (B)
        return c;
    }

    // Picks the right test based on the shape types of both bodies
    static Contact Check(const PhysicsBody& a, const PhysicsBody& b)
    {
        if (a.IsSphere() && b.IsSphere())
            return SphereSphere(a.position, a.AsSphere()->radius, b.position, b.AsSphere()->radius);

        if (a.IsSphere() && b.IsHalfspace())
            return SphereHalfspace(a.position, a.AsSphere()->radius, b.position, b.AsHalfspace()->GetNormal());

        if (a.IsHalfspace() && b.IsSphere())
        {
            // Same test with A and B swapped, then flip the normal back to "A towards B"
            Contact c = SphereHalfspace(b.position, b.AsSphere()->radius, a.position, a.AsHalfspace()->GetNormal());
            c.normal = c.normal * -1.0f;
            return c;
        }

        return Contact{};   // halfspace vs halfspace: not needed (both are always fixed)
    }

    // Collision response (separation):
    // move the bodies apart along the normal until they just touch.
    // The push is shared by inverse mass: a fixed body (inverse mass 0) never moves.
    // Then cancel the part of the velocity that drives INTO the other body.
    static void Separate(PhysicsBody& a, PhysicsBody& b, const Contact& c)
    {
        float invA = a.GetInverseMass();
        float invB = b.GetInverseMass();
        float invSum = invA + invB;
        if (invSum <= 0.0f) return;   // both fixed: nothing can move

        a.position -= c.normal * (c.penetration * invA / invSum);
        b.position += c.normal * (c.penetration * invB / invSum);

        if (invA > 0.0f)
        {
            float into = Vector2DotProduct(a.velocity, c.normal);       // A moving towards B?
            if (into > 0.0f) a.velocity -= c.normal * into;
        }
        if (invB > 0.0f)
        {
            float into = Vector2DotProduct(b.velocity, c.normal);       // B moving towards A?
            if (into < 0.0f) b.velocity -= c.normal * into;
        }
    }
};

// =====================================================
// PhysicsSimulation: owns the bodies.
// Each frame: forces -> move -> collisions
// =====================================================
class PhysicsSimulation
{
public:
    float deltaTime = 0.0f;                 // seconds, duration of the last frame
    float time = 0.0f;                      // seconds since the simulation started
    Vector2 gravity = { 0.0f, -9.81f };     // units per second^2 (direction + magnitude)
    bool paused = false;

    int solverIterations = 6;               // resolve passes per frame

    std::vector<PhysicsBody> bodies;

    // Closer than radius + this = touching the ground (so a resting sphere counts as "on the ground")
    const float CONTACT_SLOP = 0.02f;
    // Slower than this along the ground = not sliding
    const float STOP_SPEED = 0.01f;

    void AddBody(const PhysicsBody& body)
    {
        bodies.push_back(body);
    }

    void Update(float dt)
    {
        deltaTime = dt;

        // Forces are computed even when paused, so the vectors update while the ground is tilted
        ComputeForces();

        if (paused) return;

        time += dt;
        MoveBodies();
        HandleCollisions();
        RecordTrails();
    }

private:
    // ---------------------------------------------------------
    // Free body diagram of every sphere: gravity, normal, friction
    // ---------------------------------------------------------
    void ComputeForces()
    {
        for (PhysicsBody& b : bodies)
        {
            if (!b.IsSphere() || !b.active || b.isFixed) continue;

            float radius = b.AsSphere()->radius;

            // 1. Gravity is a force now: F = m * g
            b.forceGravity  = gravity * b.mass;
            b.forceNormal   = { 0.0f, 0.0f };
            b.forceFriction = { 0.0f, 0.0f };
            b.onGround = false;
            b.inPlaneForce = 0.0f;
            b.maxFriction = 0.0f;

            for (const PhysicsBody& ground : bodies)
            {
                if (!ground.IsHalfspace()) continue;

                Vector2 n = ground.AsHalfspace()->GetNormal();
                Vector2 t = ground.AsHalfspace()->GetTangent();

                // Is the sphere touching this halfspace?
                float distance = Vector2DotProduct(b.position - ground.position, n);
                if (distance > radius + CONTACT_SLOP) continue;

                // 2. Normal force: the ground pushes back exactly as hard as gravity pushes into it.
                //    Into the ground = against the normal, so take minus the dot product.
                float pushIntoGround = -Vector2DotProduct(b.forceGravity, n);
                if (pushIntoGround <= 0.0f) continue;   // gravity pulls it away from this surface

                Vector2 normalForce = n * pushIntoGround;

                // 3. What is left of gravity + normal along the ground (signed, + = along t)
                float inPlane = Vector2DotProduct(b.forceGravity + normalForce, t);

                // 4. Friction magnitude: F = mu * N
                float maxFriction = b.kFriction * pushIntoGround;

                // 5. Friction direction: opposite to the motion along the ground
                float speedAlong = Vector2DotProduct(b.velocity, t);
                float friction;   // signed, along t
                if (fabsf(speedAlong) > STOP_SPEED)
                    friction = -Sign(speedAlong) * maxFriction;   // sliding: oppose the motion
                else if (fabsf(inPlane) <= maxFriction)
                    friction = -inPlane;                           // resting: friction cancels the push, stays still
                else
                    friction = -Sign(inPlane) * maxFriction;       // starting to slide: oppose the push

                b.forceNormal   += normalForce;
                b.forceFriction += t * friction;

                b.onGround = true;
                b.groundTangent = t;
                b.inPlaneForce = inPlane;
                b.maxFriction = maxFriction;
            }

            // 6. Net force -> acceleration (Newton's 2nd law: a = F / m)
            b.forceNet = b.forceGravity + b.forceNormal + b.forceFriction;
            b.acceleration = b.forceNet * (1.0f / b.mass);
        }
    }

    void MoveBodies()
    {
        for (PhysicsBody& b : bodies)
        {
            if (!b.IsSphere() || !b.active || b.isFixed) continue;

            Vector2 t = b.groundTangent;
            float speedBefore = Vector2DotProduct(b.velocity, t);

            // Semi-implicit Euler: velocity from the net force, then position from velocity
            b.velocity += b.acceleration * deltaTime;   // v = v + a * dt

            if (b.onGround)
            {
                // Friction can slow a sphere down to 0, but never push it backwards.
                // If friction is strong enough to hold it and it just stopped (or almost stopped),
                // remove the leftover speed along the ground.
                float speedAfter = Vector2DotProduct(b.velocity, t);
                bool frictionCanHold = fabsf(b.inPlaneForce) <= b.maxFriction;
                bool stopped = fabsf(speedBefore) <= STOP_SPEED || speedBefore * speedAfter < 0.0f;
                if (frictionCanHold && stopped)
                    b.velocity -= t * speedAfter;
            }

            b.position += b.velocity * deltaTime;      // p = p + v * dt
        }
    }

    void HandleCollisions()
    {
        for (PhysicsBody& b : bodies)
            b.isOverlapping = false;

        for (int pass = 0; pass < solverIterations; pass++)
        {
            // Check every pair once (i < j)
            for (size_t i = 0; i < bodies.size(); i++)
            {
                for (size_t j = i + 1; j < bodies.size(); j++)
                {
                    PhysicsBody& a = bodies[i];
                    PhysicsBody& b = bodies[j];
                    if (!a.active || !b.active) continue;

                    Contact c = CollisionSystem::Check(a, b);
                    if (!c.hit) continue;

                    if (pass == solverIterations - 1 && c.penetration > 0.02f)
                    {
                        a.isOverlapping = true;
                        b.isOverlapping = true;
                    }

                    CollisionSystem::Separate(a, b, c);
                }
            }
        }
    }

    void RecordTrails()
    {
        const size_t maxTrail = 40;
        for (PhysicsBody& b : bodies)
        {
            if (!b.IsSphere() || b.isFixed || !b.active) continue;
            b.trail.push_back(b.position);
            if (b.trail.size() > maxTrail) b.trail.erase(b.trail.begin());
        }
    }
};

// =====================================================
// Scene: one halfspace ground + 4 spheres
// =====================================================
const int GROUND_INDEX = 0;
const float SPHERE_RADIUS = 0.5f;
const Vector2 GROUND_POINT = { 1.0f, 0.8f };   // the ground rotates around this point

// Values from the lab table
struct SphereSetup
{
    const char* name;
    Color color;
    float mass;        // kg
    float kFriction;   // mu
    float startAlong;  // start position, measured along the ground
};

const SphereSetup sphereTable[4] =
{
    { "Red",    RED,   2.0f, 0.1f, 2.5f },
    { "Green",  GREEN, 2.0f, 0.8f, 6.0f },
    { "Blue",   BLUE,  8.0f, 0.1f, 4.0f },
    { "Yellow", GOLD,  8.0f, 0.8f, 7.5f },
};

// Center of a sphere resting on the ground at distance "along" from the ground point
Vector2 PointOnGround(const PhysicsBody& ground, float along, float radius)
{
    const Halfspace* h = ground.AsHalfspace();
    return ground.position + h->GetTangent() * along + h->GetNormal() * radius;
}

// Put every sphere back at its start spot, resting on the ground
void ResetSpheres(PhysicsSimulation& sim)
{
    const PhysicsBody& ground = sim.bodies[GROUND_INDEX];
    for (PhysicsBody& b : sim.bodies)
    {
        if (!b.IsSphere()) continue;
        b.position = PointOnGround(ground, b.startAlongGround, b.AsSphere()->radius);
        b.velocity = { 0.0f, 0.0f };
        b.active = true;
        b.trail.clear();
    }
    sim.time = 0.0f;
}

void BuildScene(PhysicsSimulation& sim, float groundAngle)
{
    sim.bodies.clear();

    PhysicsBody ground(GROUND_POINT, { 0.0f, 0.0f }, std::make_shared<Halfspace>(groundAngle), DARKGRAY);
    ground.isFixed = true;
    sim.AddBody(ground);   // index 0 = GROUND_INDEX

    for (const SphereSetup& s : sphereTable)
    {
        PhysicsBody body({ 0.0f, 0.0f }, { 0.0f, 0.0f }, std::make_shared<Sphere>(SPHERE_RADIUS), s.color);
        body.name = s.name;
        body.mass = s.mass;
        body.kFriction = s.kFriction;
        body.startAlongGround = s.startAlong;
        sim.AddBody(body);
    }

    ResetSpheres(sim);
}

// Set masses and coefficients back to the lab table
void ApplyTableValues(PhysicsSimulation& sim)
{
    int k = 0;
    for (PhysicsBody& b : sim.bodies)
    {
        if (!b.IsSphere()) continue;
        b.mass = sphereTable[k].mass;
        b.kFriction = sphereTable[k].kFriction;
        k++;
    }
}

// Tilt the ground. Spheres that sit on it are carried along, so they stay on the surface
// (same distance along the ground, same speed along the ground).
void TiltGround(PhysicsSimulation& sim, float newAngle)
{
    PhysicsBody& ground = sim.bodies[GROUND_INDEX];
    Halfspace* h = ground.AsHalfspace();

    Vector2 oldT = h->GetTangent();
    std::vector<float> along(sim.bodies.size(), 0.0f);
    std::vector<float> speedAlong(sim.bodies.size(), 0.0f);
    for (size_t i = 0; i < sim.bodies.size(); i++)
    {
        along[i] = Vector2DotProduct(sim.bodies[i].position - ground.position, oldT);
        speedAlong[i] = Vector2DotProduct(sim.bodies[i].velocity, oldT);
    }

    h->angleDeg = newAngle;
    Vector2 newT = h->GetTangent();

    for (size_t i = 0; i < sim.bodies.size(); i++)
    {
        PhysicsBody& b = sim.bodies[i];
        if (!b.IsSphere() || !b.onGround) continue;
        b.position = PointOnGround(ground, along[i], b.AsSphere()->radius);
        b.velocity = newT * speedAlong[i];
    }
}

// =====================================================
// Drawing helpers
// =====================================================

// raylib only fills triangles with one winding order (back-face culling),
// so draw both orders - exactly one of them is visible.
void DrawTriangleAnyOrder(Vector2 a, Vector2 b, Vector2 c, Color col)
{
    DrawTriangle(a, b, c, col);
    DrawTriangle(a, c, b, col);
}

void DrawHalfspace(const PhysicsBody& b)
{
    const Halfspace* h = b.AsHalfspace();
    Vector2 n = h->GetNormal();
    Vector2 t = h->GetTangent();
    const float L = 100.0f;   // "infinite" for this screen

    // Solid side: a huge quad behind the plane
    Vector2 p1 = WorldToScreen(b.position - t * L);
    Vector2 p2 = WorldToScreen(b.position + t * L);
    Vector2 p3 = WorldToScreen(b.position + t * L - n * L);
    Vector2 p4 = WorldToScreen(b.position - t * L - n * L);
    Color fill = Fade(b.color, 0.15f);
    DrawTriangleAnyOrder(p1, p2, p3, fill);
    DrawTriangleAnyOrder(p1, p3, p4, fill);

    // The plane itself (a line in 2D)
    DrawLineEx(p1, p2, 3.0f, b.color);
    DrawCircleV(WorldToScreen(b.position), 5.0f, b.color);
}

// A vector as an arrow: black outline + colored line + arrow head
void DrawVectorArrow(Vector2 startWorld, Vector2 vectorWorld, Color c)
{
    if (Vector2Length(vectorWorld) < 0.03f) return;   // too small to see

    Vector2 a = WorldToScreen(startWorld);
    Vector2 b = WorldToScreen(startWorld + vectorWorld);
    Vector2 dir = Vector2Normalize(b - a);
    Vector2 side = { -dir.y, dir.x };

    float head = fminf(12.0f, Vector2Distance(a, b) * 0.5f);
    Vector2 lineEnd = b - dir * head;

    DrawLineEx(a, lineEnd, 6.0f, BLACK);
    DrawLineEx(a, lineEnd, 4.0f, c);
    DrawTriangleAnyOrder(b, lineEnd + side * (head * 0.6f), lineEnd - side * (head * 0.6f), c);
}

// Simple slider: drag with the mouse. Returns true while it is being changed.
bool Slider(int id, int& activeId, Rectangle r, float& value, float minV, float maxV)
{
    Vector2 mouse = GetMousePosition();
    Rectangle hitBox = { r.x - 8, r.y - 8, r.width + 16, r.height + 16 };

    if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT) && CheckCollisionPointRec(mouse, hitBox))
        activeId = id;
    if (IsMouseButtonReleased(MOUSE_BUTTON_LEFT) && activeId == id)
        activeId = -1;

    bool changing = false;
    if (activeId == id)
    {
        float k = Clamp((mouse.x - r.x) / r.width, 0.0f, 1.0f);
        value = minV + k * (maxV - minV);
        changing = true;
    }

    float k = (value - minV) / (maxV - minV);
    DrawRectangleRec(r, LIGHTGRAY);
    DrawRectangle((int)r.x, (int)r.y, (int)(r.width * k), (int)r.height, GRAY);
    DrawCircle((int)(r.x + r.width * k), (int)(r.y + r.height / 2), 8.0f, (activeId == id) ? ORANGE : DARKGRAY);
    return changing;
}

bool Button(Rectangle r, const char* text)
{
    bool hover = CheckCollisionPointRec(GetMousePosition(), r);
    DrawRectangleRec(r, hover ? LIGHTGRAY : Fade(LIGHTGRAY, 0.5f));
    DrawRectangleLinesEx(r, 1.0f, DARKGRAY);
    int w = MeasureText(text, 18);
    DrawText(text, (int)(r.x + (r.width - w) / 2), (int)(r.y + (r.height - 18) / 2), 18, BLACK);
    return hover && IsMouseButtonPressed(MOUSE_BUTTON_LEFT);
}

// =====================================================
int main()
{
    InitWindow(SCREEN_W, SCREEN_H, "GAME2005 Lab 6 - Kinetic Friction - Myroslav Pochynok");
    SetTargetFPS(60);

    float groundAngle = 20.0f;        // degrees
    float gravityMagnitude = 9.81f;   // units per second^2, always straight down

    PhysicsSimulation sim;
    BuildScene(sim, groundAngle);

    int activeSlider = -1;            // which slider the mouse is dragging

    while (!WindowShouldClose())
    {
        // Cap dt so a lag spike (e.g. dragging the window) can't make bodies jump through things
        float dt = fminf(GetFrameTime(), 1.0f / 30.0f);

        // ================= KEYBOARD =================
        float newAngle = groundAngle;
        if (IsKeyPressed(KEY_UP))   newAngle += 1.0f;
        if (IsKeyPressed(KEY_DOWN)) newAngle -= 1.0f;
        if (IsKeyPressed(KEY_P))    sim.paused = !sim.paused;
        if (IsKeyPressed(KEY_R))    ResetSpheres(sim);
        if (IsKeyPressed(KEY_T))    ApplyTableValues(sim);

        BeginDrawing();
        ClearBackground(RAYWHITE);

        // ================= PANEL (sliders) =================
        // Sliders are drawn and read in the same place, so this part comes before the update.
        DrawRectangle(PANEL_X, 0, SCREEN_W - PANEL_X, SCREEN_H, Fade(LIGHTGRAY, 0.3f));
        DrawLine(PANEL_X, 0, PANEL_X, SCREEN_H, GRAY);

        int x = PANEL_X + 15;
        DrawText("Lab 6 - Kinetic Friction", x, 10, 24, DARKGRAY);

        DrawText(TextFormat("Ground angle: %.0f deg   (UP/DOWN = 1 deg)", newAngle), x, 44, 18, BLACK);
        Slider(0, activeSlider, { (float)x, 68, 370, 10 }, newAngle, 0.0f, 60.0f);

        DrawText(TextFormat("Gravity: %.2f u/s^2 (down)", gravityMagnitude), x, 90, 18, BLACK);
        Slider(1, activeSlider, { (float)x, 114, 370, 10 }, gravityMagnitude, 0.0f, 20.0f);

        // Angle slider gives a float, keep whole degrees so it is easy to read
        newAngle = Clamp(roundf(newAngle), 0.0f, 60.0f);
        if (newAngle != groundAngle)
        {
            groundAngle = newAngle;
            TiltGround(sim, groundAngle);
        }
        sim.gravity = { 0.0f, -gravityMagnitude };

        // One row per sphere: mass slider + mu slider
        int row = 0;
        for (PhysicsBody& b : sim.bodies)
        {
            if (!b.IsSphere()) continue;
            int y = 140 + row * 48;

            DrawCircle(x + 10, y + 18, 10.0f, b.color);
            DrawText(b.name, x + 26, y + 9, 18, BLACK);

            DrawText(TextFormat("mass %.1f kg", b.mass), x + 100, y, 16, BLACK);
            Slider(10 + row, activeSlider, { (float)x + 100, (float)y + 24, 120, 8 }, b.mass, 0.5f, 20.0f);

            DrawText(TextFormat("mu %.2f", b.kFriction), x + 250, y, 16, BLACK);
            Slider(20 + row, activeSlider, { (float)x + 250, (float)y + 24, 120, 8 }, b.kFriction, 0.0f, 1.5f);

            b.mass = roundf(b.mass * 2.0f) / 2.0f;              // steps of 0.5 kg
            b.kFriction = roundf(b.kFriction * 100.0f) / 100.0f; // steps of 0.01
            row++;
        }

        if (Button({ (float)x, 338, 115, 30 }, "Reset (R)"))  ResetSpheres(sim);
        if (Button({ (float)x + 125, 338, 115, 30 }, sim.paused ? "Play (P)" : "Pause (P)")) sim.paused = !sim.paused;
        if (Button({ (float)x + 250, 338, 120, 30 }, "Table (T)"))  ApplyTableValues(sim);

        // ================= UPDATE =================
        sim.Update(dt);   // forces -> move -> collisions

        // A sphere that slides off the screen goes back to its start spot
        for (PhysicsBody& b : sim.bodies)
        {
            if (!b.IsSphere()) continue;
            if (b.position.x < -2.0f || b.position.y < -2.0f || b.position.x > 14.0f || b.position.y > 13.0f)
            {
                b.position = PointOnGround(sim.bodies[GROUND_INDEX], b.startAlongGround, b.AsSphere()->radius);
                b.velocity = { 0.0f, 0.0f };
                b.trail.clear();
            }
        }

        // ================= DRAW WORLD =================
        BeginScissorMode(0, 0, PANEL_X, SCREEN_H);   // keep the world out of the panel

        // Grid (1 world unit per cell)
        for (int i = 0; i <= 13; i++)
        {
            Vector2 top = WorldToScreen({ (float)i, 10.5f });
            Vector2 bottom = WorldToScreen({ (float)i, 0.0f });
            DrawLineV(top, bottom, Fade(LIGHTGRAY, 0.6f));
            DrawText(TextFormat("%d", i), (int)bottom.x - 4, (int)ORIGIN_Y + 8, 16, GRAY);
        }
        for (int j = 1; j <= 10; j++)
            DrawLineV(WorldToScreen({ 0.0f, (float)j }), WorldToScreen({ 13.0f, (float)j }), Fade(LIGHTGRAY, 0.6f));

        DrawHalfspace(sim.bodies[GROUND_INDEX]);

        // Trails
        for (const PhysicsBody& b : sim.bodies)
            for (const Vector2& p : b.trail)
                DrawCircleV(WorldToScreen(p), 2.0f, Fade(b.color, 0.4f));

        // Spheres
        for (const PhysicsBody& b : sim.bodies)
        {
            if (!b.IsSphere()) continue;
            Vector2 center = WorldToScreen(b.position);
            float radiusPx = b.AsSphere()->radius * PX_PER_UNIT;
            DrawCircleV(center, radiusPx, Fade(b.color, 0.6f));
            DrawCircleLinesV(center, radiusPx, BLACK);
            DrawText(TextFormat("%.1fkg", b.mass), (int)center.x - 18, (int)center.y - 7, 14, BLACK);
        }

        // Force vectors (drawn last so they are on top). All start at the center of the sphere.
        for (const PhysicsBody& b : sim.bodies)
        {
            if (!b.IsSphere()) continue;
            DrawVectorArrow(b.position, b.forceGravity  * FORCE_SCALE, PURPLE);   // gravity
            DrawVectorArrow(b.position, b.forceNormal   * FORCE_SCALE, GREEN);    // normal force
            DrawVectorArrow(b.position, b.forceFriction * FORCE_SCALE, ORANGE);   // friction
            DrawVectorArrow(b.position, b.velocity * VELOCITY_SCALE, RED);        // velocity
        }

        EndScissorMode();

        // ================= DRAW NUMBERS =================
        int ty = 385;
        DrawText("Sphere   |N|     |Ff|    |a|    speed  slides if", x, ty, 16, DARKGRAY);
        DrawText("          N        N     u/s^2   u/s   angle >", x, ty + 17, 14, GRAY);
        row = 0;
        for (const PhysicsBody& b : sim.bodies)
        {
            if (!b.IsSphere()) continue;
            int y = ty + 38 + row * 22;
            float criticalAngle = atanf(b.kFriction) * RAD2DEG;   // tan(angle) = mu
            DrawCircle(x + 6, y + 8, 6.0f, b.color);
            DrawText(b.name, x + 16, y, 16, BLACK);
            DrawText(TextFormat("%6.1f  %6.1f  %6.2f  %6.2f    %4.1f",
                Vector2Length(b.forceNormal), Vector2Length(b.forceFriction),
                Vector2Length(b.acceleration), Vector2Length(b.velocity), criticalAngle), x + 70, y, 16, BLACK);
            row++;
        }

        // Legend
        int ly = 530;
        DrawText("Vectors (from the sphere center):", x, ly, 18, BLACK);
        DrawRectangle(x, ly + 28, 30, 6, GREEN);   DrawText("normal force N", x + 40, ly + 22, 18, BLACK);
        DrawRectangle(x, ly + 52, 30, 6, ORANGE);  DrawText("friction  Ff = mu * |N|", x + 40, ly + 46, 18, BLACK);
        DrawRectangle(x, ly + 76, 30, 6, PURPLE);  DrawText("gravity  Fg = m * g", x + 40, ly + 70, 18, BLACK);
        DrawRectangle(x, ly + 100, 30, 6, RED);    DrawText("velocity", x + 40, ly + 94, 18, BLACK);

        DrawText(TextFormat("time %.1f s   dt %.4f s %s", sim.time, sim.deltaTime, sim.paused ? "  PAUSED" : ""),
            x, 660, 18, sim.paused ? RED : DARKGRAY);
        DrawText("Sliders: drag with the mouse", x, 686, 16, GRAY);

        // Name - bottom left
        DrawText("Myroslav Pochynok", 20, SCREEN_H - 30, 20, DARKGRAY);

        EndDrawing();
    }

    CloseWindow();
    return 0;
}
