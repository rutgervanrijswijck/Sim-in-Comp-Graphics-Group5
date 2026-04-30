#include "GravityForce.h"

GravityForce::GravityForce(const std::vector<Particle*>& particles, float gravity)
    : m_particles(particles), m_gravity(gravity) {
}

void GravityForce::apply() {
    for (int i = 0; i < m_particles.size(); ++i) {
        m_particles[i]->addForce(Vec2f(0.0f, -m_particles[i]->m_Mass * m_gravity));
    }
}
