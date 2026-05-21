#pragma once
#include "Force.h"
#include "Particle.h"
#include <vector>

class SelfCollisionForce : public Force {
private:
    std::vector<Particle*> m_particles;
    int m_width;
    int m_height;
    float m_radius;
    float m_ks;
    float m_kd;

public:
    SelfCollisionForce(std::vector<Particle*> particles, int width, int height, float radius, float ks, float kd);
    void apply() override;
    void draw() override;

    void applyImplicit(double* x, double* out, float h, const std::vector<Particle*>& pVector) override {}
    void applyJacobian(double* v_in, double* out, float h, const std::vector<Particle*>& pVector) override {}
};