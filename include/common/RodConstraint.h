#pragma once

#include "Particle.h"
#include "Constraint.h"
#include <vector>

class RodConstraint : public Constraint {
private:
    Particle* const m_p1;
    Particle* const m_p2;
    double const m_dist;

public:
    RodConstraint(Particle* p1, Particle* p2, double dist);

    void draw() override;
    double get_C() override;
    double get_Cdot() override;

    std::vector<Particle*> get_particles() override;
    std::vector<Vec2f> get_J() override;
};