#pragma once
#include "Force.h"
#include "Particle.h"
#include <vector>

class GravityForce : public Force {
private:
    std::vector<Particle*> m_particles;
    float m_gravity;

public:
    GravityForce(const std::vector<Particle*>& particles, float gravity);

    void apply() override;
};
