#include "WallForce.h"
#include <GL/glut.h>

WallForce::WallForce(std::vector<Particle*> particles, float wall_x, float ks, float kd, bool is_left_wall)
    : particles(particles), wall_x(wall_x), ks(ks), kd(kd) , is_left_wall(is_left_wall) {
}

void WallForce::apply() {
    for (size_t i = 0; i < particles.size(); i++) {
        Particle* p = particles[i];

        if (is_left_wall) {
            if (p->m_Position[0] < wall_x) {
                float penetration = wall_x - p->m_Position[0];
                float f_spring = ks * penetration;      
                float f_damp = -kd * p->m_Velocity[0];
                p->m_Force[0] += f_spring + f_damp;
            }
        }
        else {
            if (p->m_Position[0] > wall_x) {
                float penetration = p->m_Position[0] - wall_x;
                float f_spring = -ks * penetration;   
                float f_damp = -kd * p->m_Velocity[0];
                p->m_Force[0] += f_spring + f_damp;
            }
        }
    }
}

void WallForce::draw() {
    glBegin(GL_LINES);
    glColor3f(1.0f, 1.0f, 1.0f); 
    glVertex2f(wall_x, -1.0f);   
    glVertex2f(wall_x, 1.0f);  
    glEnd();
}