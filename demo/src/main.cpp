#include <raylib.h>

#include <core/config.hpp>
#include <physics/world.hpp>

#include <vector>
#include <format>
#include <cmath>

namespace {

constexpr int   kScreenW        = 1600;
constexpr int   kScreenH        = 1000;
constexpr float kPixelsPerMeter = 64.0f;
constexpr float kGroundPx       = 60.0f;
constexpr float kFixedDt        = 1.0f / 120.0f;

Vector2 toScreen(core::Vec2 pos) noexcept {
    return Vector2{
        pos.x * kPixelsPerMeter,
        (float(kScreenH) - kGroundPx) - pos.y * kPixelsPerMeter
    };
}

core::Vec2 toWorld(Vector2 screenPos) noexcept {
    return {
        screenPos.x / kPixelsPerMeter,
        (float(kScreenH) - kGroundPx - screenPos.y) / kPixelsPerMeter
    };
}

void drawBody(const physics::World& world, physics::BodyId id) {
    const auto snapshot = world.state(id);
    const physics::Shape* shape = world.shape(id);
    if (!snapshot || !shape) return;

    const Vector2 center = toScreen(snapshot->position);

    if (const auto* circle = std::get_if<physics::Circle>(shape)) {
        DrawCircleV(center, circle->radius * kPixelsPerMeter, SKYBLUE);
        core::Vec2 rimWorld = snapshot->position + core::Rot2{snapshot->angle}.rotate({circle->radius, 0.0f});

        Vector2 rim = toScreen(rimWorld);
        DrawLineEx(center, rim, 2.0f, BLACK);
    } else if (const auto* box = std::get_if<physics::Box>(shape)) {
        const float w = box->halfExtents.x * 2.0f * kPixelsPerMeter;
        const float h = box->halfExtents.y * 2.0f * kPixelsPerMeter;
        const float rotation = -snapshot->angle * RAD2DEG;
        DrawRectanglePro(Rectangle{center.x, center.y, w, h},
                         Vector2{w / 2.0f, h / 2.0f}, rotation, ORANGE);
    }
}

bool containsPoint(const physics::BodySnapshot& snap, const physics::Shape& shape, core::Vec2 point){
    if (const auto& circle = std::get_if<physics::Circle>(&shape)){
        const core::Vec2 d = point - snap.position;
        return (d.x * d.x + d.y * d.y) <= circle->radius * circle->radius;
    } else if (const auto& box = std::get_if<physics::Box>(&shape)){
        const core::Vec2 d = point - snap.position;
        const float c = std::cos(-snap.angle);
        const float s = std::sin(-snap.angle);

        const float localX = d.x * c - d.y * s;
        const float localY = d.x * s + d.y * c;

        return std::abs(localX) <= box->halfExtents.x && std::abs(localY) <= box->halfExtents.y;

    }

    return false;
}

} // namespace
enum class SpawnKind { Circle, Box };

int main() {
    using ActiveConfig = core::AccurateConfig;
    InitWindow(kScreenW, kScreenH, "Termo Physics");
    SetTargetFPS(60);

    auto world = physics::World::fromConfig<ActiveConfig>();

    std::vector<physics::BodyId> ids;

    physics::BodyDesc iceFloor{};
    iceFloor.position = {5.0f, -0.2f};
    iceFloor.mass     = 0.0f;                     // статическое тело
    iceFloor.shape    = physics::Box{{10.0f, 0.2f}};
    iceFloor.friction = 0.6f;
    ids.push_back(world.addBody(iceFloor));

    physics::BodyDesc rightWall{};
    rightWall.position = {15.0f, 0.0f};
    rightWall.mass = 0.0f;
    rightWall.shape = physics::Box{{0.2f, 15.0f}};
    ids.push_back(world.addBody(rightWall));

    physics::BodyDesc ball1{};
    ball1.position = {4.0f, 5.0f};
    ball1.mass = 1.0f;
    ball1.shape = physics::Circle{0.5f};
    ball1.velocity = {2.0f, 6.0f};
    ids.push_back(world.addBody(ball1));

    physics::BodyDesc jumpyBall{};
    jumpyBall.position = {8.0f, 5.0f};
    jumpyBall.mass = 1.0f;
    jumpyBall.shape = physics::Circle{0.5f};
    jumpyBall.velocity = {5.0f, 0.0f};
    jumpyBall.restitution = 0.8f;
    ids.push_back(world.addBody(jumpyBall));

    physics::BodyDesc box{};
    box.position = {8.0f, 6.0f};
    box.mass = 0.5f;
    box.shape = physics::Box{{0.2f, 0.2f}};
    ids.push_back(world.addBody(box));

    float accumulator = 0.0f;

    SpawnKind spawnKind = SpawnKind::Circle;
    physics::BodyId lastSpawned{};

    while (!WindowShouldClose()) {
        if (IsKeyPressed(KEY_ONE)) spawnKind = SpawnKind::Circle;
        if (IsKeyPressed(KEY_TWO)) spawnKind = SpawnKind::Box;

        accumulator += GetFrameTime();

        int substeps = 0;
        while (accumulator >= kFixedDt && substeps < 8) {
            world.step(kFixedDt);
            accumulator -= kFixedDt;
            ++substeps;
        }
        if (substeps == 8) accumulator = 0.0f;      // защита от «спирали смерти»

        const core::Vec2 mouseWorld = toWorld(GetMousePosition());
        if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT)){
            physics::BodyDesc desc{};
            desc.position = mouseWorld;
            desc.mass = 1.0f;

            if (spawnKind == SpawnKind::Circle){
                desc.shape = physics::Circle{0.5f};
                desc.restitution = 0.6f;
            } else if (spawnKind == SpawnKind::Box){
                desc.shape = physics::Box{{0.5f, 0.5f}};
            }

            const auto id = world.addBody(desc);
            lastSpawned = id;
            ids.push_back(id);
        }

        if (IsMouseButtonPressed(MOUSE_BUTTON_RIGHT)){
            for (int i = static_cast<int>(ids.size()) - 1; i >= 0; i--){
                const physics::BodyId id = ids[i];
                const auto snapshot = world.state(id);
                const auto shape = world.shape(id);
                if (!snapshot || !shape){
                    continue;
                }

                if (containsPoint(*snapshot, *shape, mouseWorld)){
                    world.removeBody(ids[i]);
                    ids.erase(ids.begin() + i);
                    break;
                }
            }
        }

        BeginDrawing();
        ClearBackground(DARKGRAY);

        for (const auto id : ids) drawBody(world, id);

        for (const auto& c : world.contacts()) {
            const Vector2 p   = toScreen(c.point);
            const Vector2 tip = toScreen(c.point + c.normal * 0.5f);
            DrawCircleV(p, 6.0f, RED);
            DrawLineEx(p, tip, 3.0f, GREEN);
        }

        DrawText(std::format("{}\nbodies={}  contacts={}  total kinetic en={:.2f}\nfigure: {}  last id: {}  generation: {}",
                core::formatConfig<ActiveConfig>(),
                world.bodyCount(), world.contacts().size(), world.totalKineticEnergy(),
                spawnKind == SpawnKind::Circle ? "circle" : "box", lastSpawned.index, lastSpawned.generation).c_str(),
                20, 20, 24, RAYWHITE);
        EndDrawing();



    }

    CloseWindow();
    return 0;
}
