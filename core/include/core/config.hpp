#pragma once

#include <concepts>
#include <string_view>
#include <tuple>
#include <format>
#include <string>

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
    static constexpr std::string_view name = "Defaults";

};

struct FastConfig : Defaults{
    static constexpr int   solverIters = 4;
    static constexpr std::string_view name = "Fast";
};

struct AccurateConfig : Defaults{
    static constexpr int   solverIters = 16;
    static constexpr std::string_view name = "Accurate";
};

template<class T>
concept PhysicsConfig = requires {
    {T::gravity}            -> std::convertible_to<float>;
    {T::defaultFriction}    -> std::convertible_to<float>;
    {T::solverIters}        -> std::convertible_to<int>;
    {T::slop}               -> std::convertible_to<float>;
    {T::positionPercent}    -> std::convertible_to<float>;
};

template<PhysicsConfig Cfg>
consteval bool isValidConfig() noexcept{
    return Cfg::solverIters > 0 &&
           Cfg::gravity >= 0.0f &&
           Cfg::defaultFriction >= 0.0f &&
           Cfg::slop >= 0.0f &&
           Cfg::positionPercent > 0.0f && Cfg::positionPercent <= 1.0f;

}

inline constexpr std::tuple<Defaults, FastConfig, AccurateConfig> kConfigs{};

template<class Func>
constexpr void forEachConfig(Func&& fn){
    std::apply([&](auto... configs){
        (fn(configs), ...);
    }, kConfigs);
}

template<PhysicsConfig Cfg>
[[nodiscard]] inline std::string formatConfig(){
    return std::format("{} | iters={} | g={:.2f}, mu={:.2f}", Cfg::name, Cfg::solverIters, Cfg::gravity, Cfg::defaultFriction);
}

static_assert(Defaults::solverIters > 0, "solver does not work without iterations");
static_assert(FastConfig::solverIters == 4);
static_assert(AccurateConfig::solverIters == 16);
static_assert(FastConfig::gravity == AccurateConfig::gravity);

static_assert(PhysicsConfig<Defaults>);
static_assert(PhysicsConfig<FastConfig>);
static_assert(PhysicsConfig<AccurateConfig>);

static_assert(core::isValidConfig<Defaults>(), "Defaults");
static_assert(core::isValidConfig<FastConfig>(), "Fast");
static_assert(core::isValidConfig<AccurateConfig>(), "Accurate");



}
