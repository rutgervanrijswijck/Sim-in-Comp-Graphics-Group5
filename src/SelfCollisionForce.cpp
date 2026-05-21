#include "SelfCollisionForce.h"
#include <cmath>
#include <cstdlib>

SelfCollisionForce::SelfCollisionForce(std::vector<Particle*> particles, int width, int height, float radius, float ks, float kd)
    : m_particles(particles), m_width(width), m_height(height), m_radius(radius), m_ks(ks), m_kd(kd) {
}

void SelfCollisionForce::apply() {
    int n = m_particles.size();

    for (int i = 0; i < n; i++) {
        int x1 = i % m_width;
        int y1 = i / m_width;

        for (int j = i + 1; j < n; j++) {
            int x2 = j % m_width;
            int y2 = j / m_width;

            if (std::abs(x1 - x2) <= 1 && std::abs(y1 - y2) <= 1) {
                continue;
            }

            Vec2f diff = m_particles[i]->m_Position - m_particles[j]->m_Position;
            float dist = sqrt(diff[0] * diff[0] + diff[1] * diff[1]);

            if (dist > 0.0001f && dist < m_radius) {
                Vec2f dir = diff / dist;
                float penetration = m_radius - dist;

                Vec2f v_diff = m_particles[i]->m_Velocity - m_particles[j]->m_Velocity;
                float damp = v_diff[0] * dir[0] + v_diff[1] * dir[1];

                float force_mag = (m_ks * penetration) - (m_kd * damp);
                Vec2f f = dir * force_mag;

                m_particles[i]->m_Force += f;
                m_particles[j]->m_Force -= f;
            }
        }
    }
}

void SelfCollisionForce::draw() {}