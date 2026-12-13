#pragma once

#include "core/vec2.hpp"
#include <variant>

namespace physics{

struct Circle { float radius{0.5f}; };
struct Box    { core::Vec2 halfExtents{0.5f, 0.5f}; };
struct AABB   { core::Vec2 min{0.0f, 0.0f}; core::Vec2 max{0.0f, 0.0f}; };


using Shape = std::variant<Circle, Box>;

[[nodiscard]] inline float momentOfInertia(const Shape& shape, float mass) noexcept {
    if (const auto* circle = std::get_if<Circle>(&shape)) {
        return 0.5f * mass * circle->radius * circle->radius;
    }
    if (const auto* box = std::get_if<Box>(&shape)) {
        return mass * (box->halfExtents.x * box->halfExtents.x +
                       box->halfExtents.y * box->halfExtents.y) / 3.0f;
    }
    return 0.0f;
}

[[nodiscard]] inline AABB computeAABB(const Shape& shape, core::Vec2 position) noexcept {
    if (const auto* circle = std::get_if<Circle>(&shape)){
        const core::Vec2 r = {circle->radius, circle->radius}; 

        return {position - r, position + r};
    }

    if (const auto* box = std::get_if<Box>(&shape)){
        return {position - box->halfExtents, position + box->halfExtents};
    }

    return {position, position};
}

}