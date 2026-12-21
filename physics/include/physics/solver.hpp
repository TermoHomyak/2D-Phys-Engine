#pragma once

#include "core/config.hpp"
#include "core/vec2.hpp"
#include "physics/body.hpp"
#include "physics/contact.hpp"
#include "core/math.hpp"

#include <algorithm>
#include <cmath>

namespace physics {

inline void solveVelocity(Contact& contact, RigidBody& a, RigidBody& b) noexcept {
    core::Vec2 rv = b.velocity - a.velocity;
    const float vn = core::dot(rv, contact.normal); 

    const float invSum = a.invMass + b.invMass;
    if (invSum <= 0.0f) return;

    const float dj = (-vn + contact.restitutionVel) / invSum;

    const float oldImpulse = contact.normalImpulse;
    contact.normalImpulse = std::max(oldImpulse + dj, 0.0f);

    const float apply = contact.normalImpulse - oldImpulse;

    const core::Vec2 normalImpulse = contact.normal * apply;

    a.velocity -= normalImpulse * a.invMass;
    b.velocity += normalImpulse * b.invMass;

    const core::Vec2 tangent = {-contact.normal.y, contact.normal.x};

    rv = b.velocity - a.velocity;
    const float vt = core::dot(rv, tangent);
    const float djt = -vt / invSum;

    const float mu = core::combineFriction(a.friction, b.friction);
    const float maxFriction = mu * contact.normalImpulse;

    const float oldTangent = contact.tangentImpulse;
    contact.tangentImpulse = std::clamp(oldTangent + djt, -maxFriction, maxFriction);
    const float applyT = contact.tangentImpulse - oldTangent;
    const core::Vec2 tangentImpulse = tangent * applyT;

    a.velocity -= tangentImpulse * a.invMass;
    b.velocity += tangentImpulse * b.invMass;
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

inline void prepareContact(Contact& contact, const RigidBody& a, const RigidBody& b) noexcept {
    float vn = core::dot(b.velocity - a.velocity, contact.normal);
    float e = std::max(a.restitution, b.restitution);

    if (vn > -core::Defaults::restitutionThreshold){
        contact.restitutionVel = 0.0f;
    } else{
        contact.restitutionVel = -e * vn;
    }
}

} // namespace physics
