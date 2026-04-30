#pragma once
class Integrator {
public:
    virtual void step(std::vector<Particle*>& pVector,
        std::vector<Force*>& fVector,
        std::vector<Constraint*>& cVector, float dt) = 0;
};