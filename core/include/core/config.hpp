#pragma once

#include <concepts>

namespace core {

struct Defaults {
    static constexpr float gravity     = 9.81f;
    static constexpr int   solverIters = 8;
    static constexpr bool  warmStart   = true;
    static constexpr int   maxContacts = 4096;
    static constexpr float slop        = 0.01f;
    static constexpr float sleepVel    = 0.05f;
    static constexpr float restitutionThreshold = 1.0f;
    static constexpr float positionPercent      = 0.8f;
    static constexpr float defaultFriction      = 0.4f;

};

struct FastConfig : Defaults{
    static constexpr int   solverIters = 4;
};

struct AccurateConfig : Defaults{
    static constexpr int   solverIters = 16;
};

template<class T>
concept PhysicsConfig = requires {
    {T::gravity}            -> std::convertible_to<float>;
    {T::defaultFriction}    -> std::convertible_to<float>;
    {T::solverIters}        -> std::convertible_to<int>;
    {T::slop}               -> std::convertible_to<float>;
    {T::positionPercent}    -> std::convertible_to<float>;
};

static_assert(Defaults::solverIters > 0, "solver does not work without iterations");
static_assert(FastConfig::solverIters == 4);
static_assert(AccurateConfig::solverIters == 16);
static_assert(FastConfig::gravity == AccurateConfig::gravity);

static_assert(PhysicsConfig<Defaults>);
static_assert(PhysicsConfig<FastConfig>);
static_assert(PhysicsConfig<AccurateConfig>);


}
