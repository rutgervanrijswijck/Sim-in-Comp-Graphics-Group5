#include "Particle.h"
#include "Force.h"
#include "Constraint.h"
#include <vector>
#include <cmath>
#include "linearSolver.h"
#include "ImplicitClothMatrix.h"
void compute_derivatives(std::vector<Particle*> pVector, std::vector<Force*> forces, std::vector<Constraint*> constraints) {

    int i;
    int m = constraints.size();

    for (i = 0; i < pVector.size(); i++) {
        pVector[i]->m_Force = Vec2f(0.0, 0.0);
    }

    for (i = 0; i < forces.size(); i++) {
        forces[i]->apply();
    }

    if (m > 0) {
        std::vector<std::vector<double>> A(m, std::vector<double>(m, 0.0));
        std::vector<double> b(m, 0.0);
        std::vector<double> lambda(m, 0.0);

        double ks = 5000.0;
        double kd = 100.0;

        for (int c_i = 0; c_i < m; c_i++) {
            double C = constraints[c_i]->get_C();
            double Cdot = constraints[c_i]->get_Cdot();
            std::vector<Particle*> p_i = constraints[c_i]->get_particles();
            std::vector<Vec2f> J_i = constraints[c_i]->get_J();

            double JWQ = 0.0;
            for (size_t k = 0; k < p_i.size(); k++) {
                JWQ += (J_i[k][0] * p_i[k]->m_Force[0] + J_i[k][1] * p_i[k]->m_Force[1]) / p_i[k]->m_Mass;
            }

            b[c_i] = -ks * C - kd * Cdot - JWQ;

            for (int c_j = 0; c_j < m; c_j++) {
                std::vector<Particle*> p_j = constraints[c_j]->get_particles();
                std::vector<Vec2f> J_j = constraints[c_j]->get_J();
                double sum = 0.0;
                for (size_t ki = 0; ki < p_i.size(); ki++) {
                    for (size_t kj = 0; kj < p_j.size(); kj++) {
                        if (p_i[ki] == p_j[kj]) {
                            sum += (J_i[ki][0] * J_j[kj][0] + J_i[ki][1] * J_j[kj][1]) / p_i[ki]->m_Mass;
                        }
                    }
                }
                A[c_i][c_j] = sum;
            }
        }

        for (int iter = 0; iter < 50; iter++) {
            for (int c_i = 0; c_i < m; c_i++) {
                double sum = 0.0;
                for (int c_j = 0; c_j < m; c_j++) {
                    if (c_i != c_j) sum += A[c_i][c_j] * lambda[c_j];
                }
                if (std::abs(A[c_i][c_i]) > 1e-6) {
                    lambda[c_i] = (b[c_i] - sum) / A[c_i][c_i];
                }
            }
        }

        for (int c_i = 0; c_i < m; c_i++) {
            std::vector<Particle*> p_i = constraints[c_i]->get_particles();
            std::vector<Vec2f> J_i = constraints[c_i]->get_J();
            for (size_t k = 0; k < p_i.size(); k++) {
                p_i[k]->m_Force[0] += J_i[k][0] * lambda[c_i];
                p_i[k]->m_Force[1] += J_i[k][1] * lambda[c_i];
            }
        }
    }

    for (size_t i = 0; i < pVector.size(); i++) {
        if (pVector[i]->m_Mass > 900000.0f) {
            pVector[i]->m_Force = Vec2f(0.0, 0.0);
            pVector[i]->m_Velocity = Vec2f(0.0, 0.0);
        }
    }
}

void simulation_step(std::vector<Particle*> pVector, std::vector<Force*> forces, std::vector<Constraint*> constraints, float dt, int integrator)
{
    int n = pVector.size();

    if (integrator == 0) {  //Euler
        compute_derivatives(pVector, forces, constraints);
        for (int i = 0; i < n; i++) {
            Vec2f acc = pVector[i]->m_Force / pVector[i]->m_Mass;
            pVector[i]->m_Velocity += acc * dt;
            pVector[i]->m_Velocity *= 0.9995f;
            pVector[i]->m_Position += pVector[i]->m_Velocity * dt;
        }
    }
    else if (integrator == 1) {  //Mid point
        std::vector<Vec2f> orig_pos(n), orig_vel(n);
        std::vector<Vec2f> a1(n), v1(n);

        for (int i = 0; i < n; i++) { 
            orig_pos[i] = pVector[i]->m_Position; orig_vel[i] = pVector[i]->m_Velocity; 
        }

        compute_derivatives(pVector, forces, constraints);
        for (int i = 0; i < n; i++) {
            a1[i] = pVector[i]->m_Force / pVector[i]->m_Mass; v1[i] = pVector[i]->m_Velocity;
            pVector[i]->m_Position = orig_pos[i] + v1[i] * (dt / 2.0f);
            pVector[i]->m_Velocity = orig_vel[i] + a1[i] * (dt / 2.0f);
        }

        compute_derivatives(pVector, forces, constraints);
        for (int i = 0; i < n; i++) {
            Vec2f a2 = pVector[i]->m_Force / pVector[i]->m_Mass; Vec2f v2 = pVector[i]->m_Velocity;
            pVector[i]->m_Velocity = orig_vel[i] + a2 * dt;
            pVector[i]->m_Velocity *= 0.9995f;
            pVector[i]->m_Position = orig_pos[i] + v2 * dt;
        }
    }
    else if (integrator == 2) {  //Runge Kutta 4
        std::vector<Vec2f> orig_pos(n), orig_vel(n);
        std::vector<Vec2f> a1(n), v1(n), a2(n), v2(n), a3(n), v3(n), a4(n), v4(n);

        for (int i = 0; i < n; i++) { orig_pos[i] = pVector[i]->m_Position; orig_vel[i] = pVector[i]->m_Velocity; }

        compute_derivatives(pVector, forces, constraints);
        for (int i = 0; i < n; i++) {
            a1[i] = pVector[i]->m_Force / pVector[i]->m_Mass; v1[i] = pVector[i]->m_Velocity;
            pVector[i]->m_Position = orig_pos[i] + v1[i] * (dt / 2.0f);
            pVector[i]->m_Velocity = orig_vel[i] + a1[i] * (dt / 2.0f);
        }

        compute_derivatives(pVector, forces, constraints);
        for (int i = 0; i < n; i++) {
            a2[i] = pVector[i]->m_Force / pVector[i]->m_Mass; v2[i] = pVector[i]->m_Velocity;
            pVector[i]->m_Position = orig_pos[i] + v2[i] * (dt / 2.0f);
            pVector[i]->m_Velocity = orig_vel[i] + a2[i] * (dt / 2.0f);
        }

        compute_derivatives(pVector, forces, constraints);
        for (int i = 0; i < n; i++) {
            a3[i] = pVector[i]->m_Force / pVector[i]->m_Mass; v3[i] = pVector[i]->m_Velocity;
            pVector[i]->m_Position = orig_pos[i] + v3[i] * dt;
            pVector[i]->m_Velocity = orig_vel[i] + a3[i] * dt;
        }

        compute_derivatives(pVector, forces, constraints);
        for (int i = 0; i < n; i++) {
            a4[i] = pVector[i]->m_Force / pVector[i]->m_Mass; v4[i] = pVector[i]->m_Velocity;
            pVector[i]->m_Velocity = orig_vel[i] + (a1[i] + a2[i] * 2.0f + a3[i] * 2.0f + a4[i]) * (dt / 6.0f);
            pVector[i]->m_Velocity *= 0.9995f;
            pVector[i]->m_Position = orig_pos[i] + (v1[i] + v2[i] * 2.0f + v3[i] * 2.0f + v4[i]) * (dt / 6.0f);
        }

    }

// In simulation_step, add another branch:
else if (integrator == 3) {  // Implicit (backward) Euler
    int n = pVector.size();

    std::vector<bool> pin_y(n, false);
    for (int i = 0; i < n; i++) pin_y[i] = pVector[i]->m_PinY;
    // ← stray `}` removed

    // Compute current forces f_n (writes into m_Force).
    compute_derivatives(pVector, forces, /*constraints=*/{});

    std::vector<double> dv(2*n, 0.0), b(2*n, 0.0), v_old(2*n, 0.0);
    for (int i = 0; i < n; i++) {
        v_old[2*i]   = pVector[i]->m_Velocity[0];
        v_old[2*i+1] = pVector[i]->m_Velocity[1];
    }

    for (int i = 0; i < n; i++) {
        b[2*i]   = dt * pVector[i]->m_Force[0];
        b[2*i+1] = dt * pVector[i]->m_Force[1];
    }
    {
        std::vector<double> jvx(2*n, 0.0);
        for (Force* f : forces)
            f->applyJacobian(v_old.data(), jvx.data(), dt, pVector);  // ← name fixed
        for (int i = 0; i < 2*n; i++) b[i] += jvx[i];
    }
    for (int i = 0; i < n; i++) if (pin_y[i]) b[2*i+1] = 0.0;

    // Solve A·dv = b
    ImplicitClothMatrix A(pVector, forces, dt, pin_y);
    int steps = 100;
    ConjGrad(2*n, &A, dv.data(), b.data(), 1e-6, &steps);

    // v_{n+1} = v_n + Δv ; x_{n+1} = x_n + h·v_{n+1}
    for (int i = 0; i < n; i++) {
        pVector[i]->m_Velocity[0] += (float)dv[2*i];
        pVector[i]->m_Velocity[1] += (float)dv[2*i+1];
        pVector[i]->m_Position[0] += dt * pVector[i]->m_Velocity[0];
        pVector[i]->m_Position[1] += dt * pVector[i]->m_Velocity[1];
    }
}
}