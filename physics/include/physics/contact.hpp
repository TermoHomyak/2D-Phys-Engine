#pragma once

#include "core/vec2.hpp"
#include "physics/body.hpp"

#include <cmath>
#include <optional>
#include <algorithm>
#include <type_traits>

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

[[nodiscard]] inline std::optional<Contact>
collideBoxes(BodyId idA, const RigidBody& a, BodyId idB, const RigidBody& b) noexcept{

    const auto* boxA = std::get_if<Box>(&a.shape);
    if (boxA == nullptr) return std::nullopt;

    const auto* boxB = std::get_if<Box>(&b.shape);
    if (boxB == nullptr) return std::nullopt;

    const core::Vec2 d = b.position - a.position;

    const float overlapX = (boxA->halfExtents.x + boxB->halfExtents.x) - std::fabs(d.x);
    const float overlapY = (boxA->halfExtents.y + boxB->halfExtents.y) - std::fabs(d.y);

    if (overlapX <= 0.0f || overlapY <= 0.0f){
        return std::nullopt;
    }

    core::Vec2 normal;
    float depth;
    core::Vec2 point;

    if (overlapX < overlapY){
        depth = overlapX;

        if (d.x < 0.0f){
            normal = {-1.0f, 0.0f};
        } else {
            normal = {1.0f, 0.0f};
        }
        const float minA = a.position.y - boxA->halfExtents.y;
        const float maxA = a.position.y + boxA->halfExtents.y;

        const float minB = b.position.y - boxB->halfExtents.y;
        const float maxB = b.position.y + boxB->halfExtents.y;

        point = {a.position.x + normal.x * boxA->halfExtents.x,
                 0.5f * (std::max(minA, minB) + std::min(maxA, maxB))};
    } else {
        depth = overlapY;

        if (d.y < 0.0f){
            normal = {0.0f, -1.0f};
        } else {
            normal = {0.0f, 1.0f};
        }
        const float minA = a.position.x - boxA->halfExtents.x;
        const float maxA = a.position.x + boxA->halfExtents.x;

        const float minB = b.position.x - boxB->halfExtents.x;
        const float maxB = b.position.x + boxB->halfExtents.x;

        point = {0.5f * (std::max(minA, minB) + std::min(maxA, maxB)),
                 a.position.y + normal.y * boxA->halfExtents.y};
    }

    return Contact{
        idA,
        idB,
        normal,
        point,
        depth
    };

}

[[nodiscard]] inline std::optional<Contact>
collideCircleBox(BodyId idA, const RigidBody& a, BodyId idB, const RigidBody& b) noexcept{
    // a - всегда Circle, b - всегда Box

    const auto* circle = std::get_if<Circle>(&a.shape);
    if (circle == nullptr) return std::nullopt;
    const float radius = circle->radius;

    const auto* box = std::get_if<Box>(&b.shape);
    if (box == nullptr) return std::nullopt;

    const core::Vec2 rel = a.position - b.position;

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
            normal = diff * (-1.0f / dist);
            point = b.position + closest;
        }

    } else {
        const float dx = box->halfExtents.x - std::fabs(rel.x);
        const float dy = box->halfExtents.y - std::fabs(rel.y);

        if (dx < dy){

            if (rel.x >= 0.0f){
                normal = {-1.0f, 0.0f};
            } else {
                normal = {1.0f, 0.0f};
            }
            depth = radius + dx;
        } else {
            if (rel.y >= 0.0f){
                normal = {0.0f, -1.0f};
            } else {
                normal = {0.0f, 1.0f};
            }
            depth = radius + dy;
        }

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


[[nodiscard]] inline std::optional<Contact>
collide(BodyId idA, const RigidBody& a, BodyId idB, const RigidBody& b) noexcept {
    return std::visit(
        [&](const auto& shapeA, const auto& shapeB) -> std::optional<Contact> {
            using A = std::decay_t<decltype(shapeA)>;
            using B = std::decay_t<decltype(shapeB)>;

            if constexpr (std::is_same_v<A, Circle> && std::is_same_v<B, Circle>) {
                return collideCircles(idA, a, idB, b);
            } else if constexpr (std::is_same_v<A, Box> && std::is_same_v<B, Box>) {
                return collideBoxes(idA, a, idB, b);
            } else if constexpr (std::is_same_v<A, Circle> && std::is_same_v<B, Box>) {
                return collideCircleBox(idA, a, idB, b);
            } else if constexpr (std::is_same_v<A, Box> && std::is_same_v<B, Circle>) {
                auto contact = collideCircleBox(idB, b, idA, a);
                if (contact.has_value()) {
                    std::swap(contact->a, contact->b);
                    contact->normal = -contact->normal;
                }
                return contact;
            } else {
                return std::nullopt;
            }
        },
        a.shape,
        b.shape
    );
}

} // namespace physics
