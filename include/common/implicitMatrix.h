// ImplicitClothMatrix.h  (new file, or put it directly in Solver.cpp)
#include "linearSolver.h"
#include "Particle.h"
#include "Force.h"

class ImplicitClothMatrix : public implicitMatrix {
public:
    ImplicitClothMatrix(std::vector<Particle*>& particles,
                        std::vector<Force*>& forces, float h,
                        const std::vector<bool>& pin_y)
        : pVec(particles), fVec(forces), h(h), pin_y(pin_y) {}

    void matVecMult(double x[], double r[]) override {
        int n = (int)pVec.size();
        // r = M·x
        for (int i = 0; i < n; i++) {
            r[2*i]   = pVec[i]->m_Mass * x[2*i];
            r[2*i+1] = pVec[i]->m_Mass * x[2*i+1];
        }
        // r += (-h²·∂f/∂x − h·∂f/∂v) · x
        // Springs' applyImplicit already returns h²·K + h·D with negative signs baked in,
        // so we SUBTRACT it from r to get (M − h²·K − h·D)·x.
        std::vector<double> tmp(2*n, 0.0);
        for (Force* f : fVec) f->applyImplicit(x, tmp.data(), h, pVec);
        for (int i = 0; i < 2*n; i++) r[i] -= tmp[i];

        // Apply pin filter: zero the y-component of pinned particles
        for (int i = 0; i < n; i++) if (pin_y[i]) r[2*i+1] = 0.0;
    }
private:
    std::vector<Particle*>& pVec;
    std::vector<Force*>& fVec;
    float h;
    std::vector<bool> pin_y;
};