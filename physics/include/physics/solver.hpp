#pragma once

#include "core/config.hpp"
#include "core/vec2.hpp"
#include "physics/body.hpp"
#include "physics/contact.hpp"

#include <algorithm>
#include <cmath>

namespace physics {

inline void solveVelocity(Contact& contact, RigidBody& a, RigidBody& b) noexcept {
    const core::Vec2 rv = b.velocity - a.velocity;
    const float vn = core::dot(rv, contact.normal); 
    if (vn > 0.0f) return;

    const float invSum = a.invMass + b.invMass;
    if (invSum <= 0.0f) return;

    float e = std::max(a.restitution, b.restitution);
    if (std::fabs(vn) < core::Defaults::restitutionThreshold){
        e = 0.0f;
    }

    const float j = -(1.0f + e) * vn / invSum;
    const core::Vec2 impulse = contact.normal * j;

    a.velocity -= impulse * a.invMass;
    b.velocity += impulse * b.invMass;
}


inline void correctPosition(Contact& contact, RigidBody& a, RigidBody& b) noexcept {
    float contactDepth = contact.depth - core::Defaults::slop;
    if (contactDepth <= 0.0f) return;

    const float invSum = a.invMass + b.invMass;
    if (invSum <= 0.0f) return;

    const float dist = contactDepth * core::Defaults::positionPercent;

    const core::Vec2 correction = contact.normal * (dist / invSum);

    a.position -= correction * a.invMass;
    b.position += correction * b.invMass;
}
} // namespace physics
