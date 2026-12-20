#pragma once

#include "core/vec2.hpp"
#include "physics/shape.hpp"
#include <cstdint>
#include <concepts>

namespace physics{

struct BodyId {
    std::uint32_t index{};
    std::uint32_t generation{};
    friend bool operator==(BodyId, BodyId) = default;
};

struct RigidBody {
    core::Vec2 position{};
    core::Vec2 velocity{};

    float angle{0.0f};
    float angularVelocity{0.0f};

    float invMass{0.0f};
    float invInertia{0.0f};

    float friction{0.4f};
    float restitution{0.2f};

    Shape shape{Circle{}};

    [[nodiscard]] bool isStatic() const noexcept { return invMass == 0.0f; }
};

template<class T>
concept HasMass = requires(T& body) {
    { body.invMass }         -> std::convertible_to<float>;
};

template<class T>
concept HasPosition = requires(T& body) {
    { body.position }       -> std::same_as<core::Vec2&>;
};

template<class T>
concept HasVelocity = requires(T& body) {
    { body.velocity }       -> std::same_as<core::Vec2&>;
};

template<class T>
concept BodyLike = requires(T& body) {
    requires HasMass<T> && HasPosition<T> && HasVelocity<T>;
    { body.angle }           -> std::same_as<float&>;
    { body.angularVelocity } -> std::convertible_to<float>;
};

static_assert(BodyLike<RigidBody>);

template<class B>
    requires(HasMass<B> && HasVelocity<B>)
void integrateVelocity(B& body, core::Vec2 gravity, float dt) noexcept {
    if (body.invMass == 0.0f) return;
    body.velocity += gravity * dt;
}

template<BodyLike B>
void integratePosition(B& body, float dt) noexcept {
    if (body.invMass == 0.0f) return;
    body.position += body.velocity * dt;
    body.angle += body.angularVelocity * dt;

}


}