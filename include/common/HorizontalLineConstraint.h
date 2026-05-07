#pragma once

#include "Particle.h"
#include "Constraint.h"
#include <vector>

class HorizontalLineConstraint : public Constraint {
private:
    Particle* p;
    float y_fixed;

public:
    HorizontalLineConstraint(Particle* p, float y);

    void draw();
    double get_C();
    double get_Cdot();
    std::vector<Vec2f> get_J();
    std::vector<Particle*> get_particles();
};