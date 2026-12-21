#pragma once

#include "core/vec2.hpp"

namespace core {

    [[nodiscard]] constexpr float constexprSqrt(float x) noexcept{
        if (x <= 0.0f) return 0.0f;
        float curr = (x >= 1.0f) ? x : 1.0f;

        for (int i = 0; i < 32; ++i){
            const float next = 0.5f * (curr + x / curr);
            if (next == curr){
                break;
            } else{
                curr = next;
            }
        }
        
        return curr;
    }

    [[nodiscard]] constexpr float combineFriction(float a, float b) noexcept {
        if (a < 0 || b < 0) return 0.0f;
        return core::constexprSqrt(a * b);
    }

    [[nodiscard]] constexpr float kineticEnergy(float invMass, core::Vec2 velocity,
                                                float invInertia = 0.0f, float angularVelocity = 0.0f) noexcept {
        float en = 0.0f;

        if (invMass > 0.0f){
            en += 0.5f * (1.0f / invMass) * velocity.lengthSq();
        }

        if (invInertia > 0.0f){
            en += 0.5f * (1.0f / invInertia) * angularVelocity * angularVelocity;
        }
        
        return en;
    }

    [[nodiscard]] constexpr core::Vec2 linearMomentum(float invMass, core::Vec2 velocity) noexcept{
        if (invMass <= 0.0f) return core::Vec2{0.0f, 0.0f};
        return velocity * (1.0f / invMass);
    }


    static_assert(constexprSqrt(0.0f) == 0.0f);
    static_assert(constexprSqrt(4.0f) == 2.0f);
    static_assert(constexprSqrt(9.0f) == 3.0f);

    static_assert(combineFriction(-1.0f, 2.0f) == 0.0f);
    static_assert(combineFriction(2.0f, 8.0f) == 4.0f);

    static_assert(kineticEnergy(0.5f, {3.0f, 4.0f}) == 25.0f);
    static_assert(kineticEnergy(0.0f, {0.0f, 0.0f}, 0.5f, 4.0f) == 16.0f);
    static_assert(linearMomentum(0.5f, {3.0f, 4.0f}) == core::Vec2{6.0f, 8.0f});
}