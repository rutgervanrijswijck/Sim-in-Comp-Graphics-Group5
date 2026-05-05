#pragma once
#include <vector>
    
class Constraint {
public:
    virtual ~Constraint() {}

    virtual void draw() = 0;

    virtual double get_C() = 0;
    virtual double get_Cdot() = 0;
    virtual std::vector<Particle*> get_particles() = 0;
    virtual std::vector<Vec2f> get_J() = 0;
};  