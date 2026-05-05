#include <GravityForce.h>
#include <GL/glut.h>

GravityForce::GravityForce(std::vector<Particle*> particles, const Vec2f& gravity) :
    m_particles(particles), m_gravity(gravity) {}

void GravityForce::apply() {
    for (int i = 0; i < m_particles.size(); i++) {
        m_particles[i]->m_Force += m_gravity * m_particles[i]->m_Mass;
    }
}


void GravityForce::draw() {}