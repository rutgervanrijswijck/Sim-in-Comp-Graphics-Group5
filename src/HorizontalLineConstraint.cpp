#include "HorizontalLineConstraint.h"

HorizontalLineConstraint::HorizontalLineConstraint(Particle* p, float y) : p(p), y_fixed(y) {}

void HorizontalLineConstraint::draw() {}

double HorizontalLineConstraint::get_C() {
    return p->m_Position[1] - y_fixed;
}

double HorizontalLineConstraint::get_Cdot() {
    return p->m_Velocity[1];
}
    
std::vector<Vec2f> HorizontalLineConstraint::get_J() {
    std::vector<Vec2f> J;
    J.push_back(Vec2f(0.0, 1.0));
    return J;
}

std::vector<Particle*> HorizontalLineConstraint::get_particles() {
    std::vector<Particle*> particles;
    particles.push_back(p);
    return particles;
}