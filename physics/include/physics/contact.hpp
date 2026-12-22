#pragma once

#include "core/vec2.hpp"
#include "physics/body.hpp"

#include <cmath>
#include <optional>
#include <algorithm>
#include <type_traits>
#include <array>
#include <cstdint>

namespace physics {

struct Contact {
    BodyId     a{};
    BodyId     b{};
    core::Vec2 normal{};      // единичный вектор, направлен от центра a к центру b
    core::Vec2 point{};       // точка контакта в мировых координатах
    float      depth{0.0f};   // насколько формы залезли друг в друга, > 0

    float normalImpulse{0.0f};
    float tangentImpulse{0.0f};
    float restitutionVel{0.0f};
};

struct ContactManifold
{
    std::array<Contact, 2> contacts{};
    std::uint8_t count{0};

    void add(const Contact& c) noexcept{
        if (count < 2){
            contacts[count++] = c;
        }
    }
};


[[nodiscard]] inline std::optional<Contact>
collideCircles(BodyId idA, const RigidBody& a, BodyId idB, const RigidBody& b) noexcept {
    const auto* circleA = std::get_if<Circle>(&a.shape);
    if (circleA == nullptr) return std::nullopt;
    const float ra = circleA->radius;

    const auto* circleB = std::get_if<Circle>(&b.shape);
    if (circleB == nullptr) return std::nullopt;
    const float rb = circleB->radius;

    core::Vec2 d = b.position - a.position;

    const float distSq = d.lengthSq();
    const float sumR = ra + rb;
    if (distSq >= sumR * sumR) return std::nullopt;
    const float dist = std::sqrt(distSq);  
    core::Vec2 normal;
    
    if (dist < 1e-6f){
        normal = {1.0f, 0.0f};
    } else{
        normal = d * (1.0f / dist);
    }
    const float depth = sumR - dist;
    return Contact{
        idA,
        idB,
        normal,
        a.position + normal * (ra - depth * 0.5f),
        depth
    };
}

namespace detail {

struct ClipResult {
    std::array<core::Vec2, 2> points{};
    std::uint8_t count{0};
};

[[nodiscard]] inline float projectBox(
    const Box& box, core::Vec2 axisX, core::Vec2 axisY, core::Vec2 axis) noexcept
{
    return box.halfExtents.x * std::fabs(core::dot(axisX, axis))
         + box.halfExtents.y * std::fabs(core::dot(axisY, axis));
}

[[nodiscard]] inline ClipResult findIncidentFace(
    const Box& incBox, core::Vec2 incPos, core::Vec2 incX, core::Vec2 incY, core::Vec2 refNormal) noexcept
{
    struct Face {
        core::Vec2 normal;
        core::Vec2 side;
        float halfNormal;
        float halfSide;
    };

    const std::array<Face, 4> faces = {{
        { incX, incY, incBox.halfExtents.x, incBox.halfExtents.y},
        {-incX, incY, incBox.halfExtents.x, incBox.halfExtents.y},
        { incY, incX, incBox.halfExtents.y, incBox.halfExtents.x},
        {-incY, incX, incBox.halfExtents.y, incBox.halfExtents.x}
    }};

    std::size_t bestIdx = 0;
    float minDot = core::dot(faces[0].normal, refNormal);
    for (std::size_t i = 1; i < faces.size(); ++i) {
        const float d = core::dot(faces[i].normal, refNormal);
        if (d < minDot) {
            minDot = d;
            bestIdx = i;
        }
    }

    const auto& f = faces[bestIdx];
    const core::Vec2 center = incPos + f.normal * f.halfNormal;
    return ClipResult{{center - f.side * f.halfSide, center + f.side * f.halfSide}, 2};
}

[[nodiscard]] inline ClipResult clipSegmentToLine(
    const ClipResult& in, core::Vec2 lineNormal, float offset) noexcept
{
    ClipResult out{};
    if (in.count == 0) return out;
    if (in.count == 1) {
        if (core::dot(lineNormal, in.points[0]) - offset <= 0.0f) {
            out.points[out.count++] = in.points[0];
        }
        return out;
    }

    const float dist0 = core::dot(lineNormal, in.points[0]) - offset;
    const float dist1 = core::dot(lineNormal, in.points[1]) - offset;

    if (dist0 <= 0.0f) out.points[out.count++] = in.points[0];
    if (dist1 <= 0.0f) out.points[out.count++] = in.points[1];

    if (dist0 * dist1 < 0.0f && out.count < 2) {
        const float t = dist0 / (dist0 - dist1);
        out.points[out.count++] = in.points[0] + (in.points[1] - in.points[0]) * t;
    }

    return out;
}

} // namespace detail

[[nodiscard]] inline ContactManifold
collideBoxes(BodyId idA, const RigidBody& a, BodyId idB, const RigidBody& b) noexcept {
    const auto* boxA = std::get_if<Box>(&a.shape);
    if (boxA == nullptr) return {};

    const auto* boxB = std::get_if<Box>(&b.shape);
    if (boxB == nullptr) return {};

    const core::Rot2 rotA{a.angle};
    const core::Rot2 rotB{b.angle};

    const core::Vec2 aX = rotA.rotate({1.0f, 0.0f});
    const core::Vec2 aY = rotA.rotate({0.0f, 1.0f});
    const core::Vec2 bX = rotB.rotate({1.0f, 0.0f});
    const core::Vec2 bY = rotB.rotate({0.0f, 1.0f});

    const std::array<core::Vec2, 4> axes = {aX, aY, bX, bY};
    const core::Vec2 d = b.position - a.position;

    float bestDepth = 0.0f;
    std::size_t bestAxis = 0;

    for (std::size_t i = 0; i < axes.size(); ++i) {
        const float projA = detail::projectBox(*boxA, aX, aY, axes[i]);
        const float projB = detail::projectBox(*boxB, bX, bY, axes[i]);
        const float overlap = projA + projB - std::fabs(core::dot(d, axes[i]));
        if (overlap <= 0.0f) {
            return {};
        }
        if (i == 0 || overlap < bestDepth) {
            bestDepth = overlap;
            bestAxis = i;
        }
    }

    core::Vec2 bestNormal = axes[bestAxis];
    if (core::dot(d, bestNormal) < 0.0f) {
        bestNormal = -bestNormal;
    }

    const bool refIsA = bestAxis < 2;
    const core::Vec2 refNormal = refIsA ? bestNormal : -bestNormal;
    const core::Vec2 refPos    = refIsA ? a.position : b.position;
    const Box&       refBox    = refIsA ? *boxA : *boxB;

    const bool alongRefX = (bestAxis == 0 || bestAxis == 2);
    const float refHalfNormal = alongRefX ? refBox.halfExtents.x : refBox.halfExtents.y;
    const float refHalfSide   = alongRefX ? refBox.halfExtents.y : refBox.halfExtents.x;

    const core::Vec2 refCenter = refPos + refNormal * refHalfNormal;
    const core::Vec2 sideDir   = refNormal.perp();

    const auto incident = refIsA
        ? detail::findIncidentFace(*boxB, b.position, bX, bY, refNormal)
        : detail::findIncidentFace(*boxA, a.position, aX, aY, refNormal);

    const float posSideOffset = core::dot(sideDir, refCenter) + refHalfSide;
    const float negSideOffset = core::dot(-sideDir, refCenter) + refHalfSide;

    auto clipped = detail::clipSegmentToLine(incident, sideDir, posSideOffset);
    clipped = detail::clipSegmentToLine(clipped, -sideDir, negSideOffset);

    const float refFaceOffset = core::dot(refNormal, refCenter);
    ContactManifold manifold{};

    for (std::uint8_t i = 0; i < clipped.count; ++i) {
        const core::Vec2 p = clipped.points[i];
        const float penetration = refFaceOffset - core::dot(refNormal, p);
        if (penetration >= 0.0f) {
            manifold.add(Contact{
                idA,
                idB,
                bestNormal,
                p,
                penetration
            });
        }
    }

    return manifold;
}

[[nodiscard]] inline std::optional<Contact>
collideCircleBox(BodyId idA, const RigidBody& a, BodyId idB, const RigidBody& b) noexcept{
    // a - всегда Circle, b - всегда Box
    const core::Rot2 rotB{b.angle};

    const auto* circle = std::get_if<Circle>(&a.shape);
    if (circle == nullptr) return std::nullopt;
    const float radius = circle->radius;

    const auto* box = std::get_if<Box>(&b.shape);
    if (box == nullptr) return std::nullopt;

    const core::Vec2 rel = rotB.unrotate(a.position - b.position);


    const core::Vec2 closest = {std::clamp(rel.x, -box->halfExtents.x, box->halfExtents.x),
                                std::clamp(rel.y, -box->halfExtents.y, box->halfExtents.y)};
    
    const core::Vec2 diff = rel - closest;
    const float distSq = diff.lengthSq();

    float depth;
    core::Vec2 normal;
    core::Vec2 point;

    if (distSq > 1e-12f){
        if (distSq >= radius * radius){
            return std::nullopt;
        } else {
            const float dist = std::sqrt(distSq);
            depth = radius - dist;
            normal = rotB.rotate(diff * (-1.0f / dist));
            point = b.position + rotB.rotate(closest);
        }

    } else {
        const float dx = box->halfExtents.x - std::fabs(rel.x);
        const float dy = box->halfExtents.y - std::fabs(rel.y);
        core::Vec2 localNormal;

        if (dx < dy){

            if (rel.x >= 0.0f){
                localNormal = {-1.0f, 0.0f};
            } else {
                localNormal = {1.0f, 0.0f};
            }
            depth = radius + dx;
        } else {
            if (rel.y >= 0.0f){
                localNormal = {0.0f, -1.0f};
            } else {
                localNormal = {0.0f, 1.0f};
            }
            depth = radius + dy;
        }

        normal = rotB.rotate(localNormal);
        point = a.position + normal * radius;
        

    }

    return Contact{
        idA,
        idB,
        normal,
        point,
        depth
    };
}


[[nodiscard]] inline ContactManifold
collide(BodyId idA, const RigidBody& a, BodyId idB, const RigidBody& b) noexcept {
    return std::visit(
        [&](const auto& shapeA, const auto& shapeB) -> ContactManifold {
            ContactManifold manifold{};
            using A = std::decay_t<decltype(shapeA)>;
            using B = std::decay_t<decltype(shapeB)>;

            if constexpr (std::is_same_v<A, Circle> && std::is_same_v<B, Circle>) {
                auto contact = collideCircles(idA, a, idB, b);
                if (contact.has_value()){
                    manifold.add(*contact);
                }

            } else if constexpr (std::is_same_v<A, Box> && std::is_same_v<B, Box>) {
                return collideBoxes(idA, a, idB, b);

            } else if constexpr (std::is_same_v<A, Circle> && std::is_same_v<B, Box>) {
                auto contact = collideCircleBox(idA, a, idB, b);
                if (contact.has_value()){
                    manifold.add(*contact);
                }

            } else if constexpr (std::is_same_v<A, Box> && std::is_same_v<B, Circle>) {
                auto contact = collideCircleBox(idB, b, idA, a);
                if (contact.has_value()) {
                    std::swap(contact->a, contact->b);
                    contact->normal = -contact->normal;
                    manifold.add(*contact);
                }
            }

            return manifold;
        },
        a.shape,
        b.shape
    );
}

} // namespace physics
