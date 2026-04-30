#include "GravityForce.h"

// Constructor implementation
GravityForce::GravityForce(const std::vector<Particle*>& particles, float gravity)
    : m_particles(particles), m_gravity(gravity) {
}

// Apply implementation
void GravityForce::apply() {
    for (int i = 0; i < m_particles.size(); ++i) {
        // Apply gravitational force downwards (usually the Y-axis)
        // F = m * g (Assuming your Particle class has m_Mass and an m_Force vector)
        // Note: If your skeleton uses a different variable name for force or mass, 
        // you will need to adjust "m_Force" and "m_Mass" to match Particle.h
        
        m_particles[i]->m_Force[1] -= m_particles[i]->m_Mass * m_gravity; 
    }
}