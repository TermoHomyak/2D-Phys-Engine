#include "physics/world.hpp"

#include <utility>
#include <vector>
#include <cstdint>
#include "physics/solver.hpp"
#include "core/config.hpp"
#include "core/math.hpp"

namespace physics {

struct World::Impl {
    core::Vec2                 gravity{};
    int                        solverIters;
    float                      defaultFriction;
    std::vector<RigidBody>     bodies;
    std::vector<std::uint32_t> generations;
    std::vector<Contact>       contacts;
    std::vector<std::uint8_t>  alive;
    std::vector<std::uint32_t> freeList;
    std::size_t                activeCount{0};

    explicit Impl(core::Vec2 g, int iterations, float friction) : gravity{g}, solverIters{iterations}, defaultFriction{friction} {
        bodies.reserve(256);
        generations.reserve(256);
        alive.reserve(256);
    }

    [[nodiscard]] bool valid(BodyId id) const noexcept {
        return (id.index < bodies.size()) && (generations[id.index] == id.generation) && (alive[id.index] != 0);
    }
};

World::World(core::Vec2 gravity) : World(gravity, core::Defaults::solverIters, core::Defaults::defaultFriction) {}
World::World(core::Vec2 gravity, int iterations, float defaultFriction) : impl_{std::make_unique<Impl>(gravity, iterations, defaultFriction)} {}

World::~World() = default;

World::World(World&& other) noexcept            = default;
World& World::operator=(World&& other) noexcept = default;

BodyId World::addBody(const BodyDesc& desc) {
    RigidBody body{};
    body.position    = desc.position;
    body.shape       = desc.shape;
    body.friction    = desc.friction.value_or(impl_ -> defaultFriction);
    body.restitution = desc.restitution;
    body.velocity    = desc.velocity;

    if (desc.mass > 0.0f) {
        body.invMass = 1.0f / desc.mass;
        const float inertia = momentOfInertia(desc.shape, desc.mass);
        body.invInertia = inertia > 0.0f ? 1.0f / inertia : 0.0f;
    }

    if (!impl_->freeList.empty()){
        std::uint32_t index = impl_->freeList.back();

        impl_->freeList.pop_back();
        impl_->bodies[index] = body;
        impl_->alive[index] = 1;
        ++impl_->activeCount;

        return BodyId{index, impl_->generations[index]};
    }

    impl_->bodies.push_back(body);
    impl_->generations.push_back(1u);
    impl_->alive.push_back(1);
    ++impl_->activeCount;
    return BodyId{static_cast<std::uint32_t>(impl_->bodies.size() - 1u), 1u};

}

bool World::removeBody(BodyId id){
    if (!impl_->valid(id)) return false;
    
    impl_->alive[id.index] = 0;
    ++impl_->generations[id.index];
    impl_->freeList.push_back(id.index);
    --impl_->activeCount;
    return true;
}

void World::step(float dt) {
    for (std::size_t i = 0; i < impl_->bodies.size(); i++) {
        if (!impl_->alive[i]) continue;

        auto& body = impl_->bodies[i];

        integrateVelocity(body, impl_->gravity, dt);
    }

    impl_->contacts.clear();
    auto& bodies = impl_->bodies;

    for (std::size_t i = 0; i < bodies.size(); ++i) {
        if (!impl_->alive[i]) continue;
        for (std::size_t j = i + 1; j < bodies.size(); ++j) {
            if (!impl_->alive[j]) continue;

            if (bodies[i].isStatic() && bodies[j].isStatic()) continue;

            const auto manifold = collide(
                        BodyId{static_cast<std::uint32_t>(i), impl_->generations[i]}, bodies[i],
                        BodyId{static_cast<std::uint32_t>(j), impl_->generations[j]}, bodies[j]
            );

            for(int i = 0; i < manifold.count; i++){
                impl_->contacts.push_back(manifold.contacts[i]);
            }
        }
    }

    for (auto& contact : impl_->contacts) {
        prepareContact(contact, bodies[contact.a.index], bodies[contact.b.index]);
    }

    for (int iter = 0; iter < impl_->solverIters; ++iter) {
        for (auto& contact : impl_->contacts) {
            solveVelocity(contact, bodies[contact.a.index], bodies[contact.b.index]);
        }
    }

    for (auto& contact : impl_->contacts) {
        correctPosition(contact, bodies[contact.a.index], bodies[contact.b.index]);
    }

    for (std::size_t i = 0; i < impl_->bodies.size(); i++) {
        if (!impl_->alive[i]) continue;

        auto& body = impl_->bodies[i];

        integratePosition(body, dt);
    }
}


std::optional<BodySnapshot> World::state(BodyId id) const {
    if (!impl_->valid(id)) return std::nullopt;
    const RigidBody& body = impl_->bodies[id.index];
    return BodySnapshot{body.position, body.angle};
}

const Shape* World::shape(BodyId id) const {
    if (!impl_->valid(id)) return nullptr;
    return &impl_->bodies[id.index].shape;
}

std::size_t World::bodyCount() const noexcept {
    return impl_->activeCount;
}

std::span<const Contact> World::contacts() const noexcept {
    return impl_->contacts;
}

float World::totalKineticEnergy() const noexcept{
    float total = 0.0f;
    for (std::size_t i = 0; i < impl_->bodies.size(); i++){
        if (!impl_->alive[i]) continue;

        const auto& body = impl_->bodies[i];
        total += core::kineticEnergy(body.invMass, body.velocity,
                                                  body.invInertia, body.angularVelocity);
    }
    return total;
}
} // namespace physics
