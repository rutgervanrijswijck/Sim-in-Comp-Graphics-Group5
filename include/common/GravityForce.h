#pragma once

#include "Force.h"
#include "Particle.h"
#include <vector>

class GravityForce : public Force {
public:
    GravityForce(std::vector<Particle*> particles, const Vec2f& gravity);

    void apply();
    void draw();

private:

    std::vector<Particle*> m_particles;
    Vec2f m_gravity;

};