#pragma once

#include "core/config.hpp"
#include "core/vec2.hpp"
#include "physics/body.hpp"
#include "physics/contact.hpp"
#include "core/math.hpp"

#include <algorithm>
#include <cmath>

namespace physics {

inline core::Vec2 pointVelocity(const RigidBody& body, core::Vec2 r) noexcept {
    return body.velocity + core::cross(body.angularVelocity, r);
}

inline void applyImpulse(RigidBody& a, RigidBody& b, core::Vec2 rA, core::Vec2 rB, core::Vec2 impulse) noexcept {
    a.velocity -= impulse * a.invMass;
    a.angularVelocity -= core::cross(rA, impulse) * a.invInertia;

    b.velocity += impulse * b.invMass;
    b.angularVelocity += core::cross(rB, impulse) * b.invInertia;
}

inline void solveVelocity(Contact& contact, RigidBody& a, RigidBody& b) noexcept {
    const core::Vec2 rA = contact.point - a.position;
    const core::Vec2 rB = contact.point - b.position;

    core::Vec2 rv = pointVelocity(b, rB) - pointVelocity(a, rA);
    const float vn = core::dot(rv, contact.normal); 

    const float rnA = core::cross(rA, contact.normal);
    const float rnB = core::cross(rB, contact.normal);
    const float kNormal = a.invMass + b.invMass + rnA * rnA * a.invInertia + rnB * rnB * b.invInertia;

    if (kNormal <= 0.0f) return;

    const float dj = (-vn + contact.restitutionVel) / kNormal;

    const float oldImpulse = contact.normalImpulse;
    contact.normalImpulse = std::max(oldImpulse + dj, 0.0f);

    const float apply = contact.normalImpulse - oldImpulse;

    const core::Vec2 normalImpulse = contact.normal * apply;

    applyImpulse(a, b, rA, rB, normalImpulse);

//tangent

    const core::Vec2 tangent = {-contact.normal.y, contact.normal.x};

    rv = pointVelocity(b, rB) - pointVelocity(a, rA);
    const float vt = core::dot(rv, tangent);

    const float rtA = core::cross(rA, tangent);
    const float rtB = core::cross(rB, tangent);

    const float kTangent = a.invMass + b.invMass + rtA * rtA * a.invInertia + rtB * rtB * b.invInertia;
    if (kTangent <= 0.0f) return;

    const float djt = -vt / kTangent;

    const float mu = core::combineFriction(a.friction, b.friction);
    const float maxFriction = mu * contact.normalImpulse;

    const float oldTangent = contact.tangentImpulse;
    contact.tangentImpulse = std::clamp(oldTangent + djt, -maxFriction, maxFriction);
    const float applyT = contact.tangentImpulse - oldTangent;
    const core::Vec2 tangentImpulse = tangent * applyT;

    applyImpulse(a, b, rA, rB, tangentImpulse);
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
    const core::Vec2 rA = contact.point - a.position;
    const core::Vec2 rB = contact.point - b.position;
    const core::Vec2 rv = pointVelocity(b, rB) - pointVelocity(a, rA);

    const float vn = core::dot(rv, contact.normal);
    const float e = std::max(a.restitution, b.restitution);

    if (vn > -core::Defaults::restitutionThreshold){
        contact.restitutionVel = 0.0f;
    } else{
        contact.restitutionVel = -e * vn;
    }
}

} // namespace physics
