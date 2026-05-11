#include "Angularspringforce.h"
#include <cmath>
#include <GL/glut.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

Angularspringforce::Angularspringforce(Particle* p1, Particle* p2, Particle* p3, double rest_angle ,double ks , double kd)
    : m_p1(p1), m_p2(p2), m_p3(p3), m_rest_angle(rest_angle), m_ks(ks), m_kd(kd) {}
    void Angularspringforce::apply() {
    Vec2f r1 = m_p1->m_Position - m_p2->m_Position;
    Vec2f r3 = m_p3->m_Position - m_p2->m_Position;
    double L1_sq = r1[0]*r1[0] + r1[1]*r1[1];
    double L2_sq = r3[0]*r3[0] + r3[1]*r3[1];

    if (L1_sq == 0 || L2_sq == 0) return; // if overlapping stop


    double cross = r1[0]*r3[1] - r1[1]*r3[0];
    double dot = r1[0]*r3[0] + r1[1]*r3[1];
    double theta = atan2(cross, dot);


    Vec2f grad1 ( r1[1]/ L1_sq, - r1[0]/ L1_sq);
    Vec2f grad3 ( - r3[1]/ L2_sq, r3[0]/ L2_sq);    
    Vec2f grad2 (- grad1[0] - grad3[0], - grad1[1] - grad3[1]);
    //chain rule
    const Vec2f& v1 = m_p1->m_Velocity;
    const Vec2f& v2 = m_p2->m_Velocity;
    const Vec2f& v3 = m_p3->m_Velocity;
    double theta_dot = (v1[0]*grad1[0] + grad1[1]*v1[1]) + (v2[0]*grad2[0] + grad2[1]*v2[1]) + (v3[0]*grad3[0] + grad3[1]*v3[1]);

    //keep delta around -pi to pi so the spring takes the shorter path 
    double delta = theta - m_rest_angle;
    while (delta > M_PI) delta -= 2 * M_PI;
    while (delta < -M_PI) delta += 2 * M_PI;

    // the force on theta , back to the particles
    double scalar = - m_ks * delta - m_kd * theta_dot;

    m_p1->m_Force[0] += scalar * grad1[0];
    m_p1->m_Force[1] += scalar * grad1[1];
    m_p2->m_Force[0] += scalar * grad2[0];
    m_p2->m_Force[1] += scalar * grad2[1];
    m_p3->m_Force[0] += scalar * grad3[0];
    m_p3->m_Force[1] += scalar * grad3[1];
}
// draw the two limbs in a different color to show the angle 
// and a small arc to show that the spring exists separately from any other spring that along the same lines 

void Angularspringforce::draw() {
    glColor3f(0.80f, 0.45f, 0.95f); 
    glBegin(GL_LINES);
    glVertex2f(m_p1->m_Position[0], m_p1->m_Position[1]);
    glVertex2f(m_p2->m_Position[0], m_p2->m_Position[1]);
    
    glEnd();
     
    glColor3f(0.0, 0.0, 1.0); // blue for the second limb
    glBegin(GL_LINES);
    glVertex2f(m_p2->m_Position[0], m_p2->m_Position[1]);
    glVertex2f(m_p3->m_Position[0], m_p3->m_Position[1]);
    glEnd();
     
    // draw an arc to represent the angular spring
    Vec2f r1 = m_p1->m_Position - m_p2->m_Position;
    Vec2f r3 = m_p3->m_Position - m_p2->m_Position;
    double arc_radius = 0.025; // arbitrary radius for the arc
    int num_segments = 16; // number of segments to approximate the arc

    glColor3f(0.0, 1.0, 0.0);
    double a1 = atan2(r1[1], r1[0]);
        double a3 = atan2(r3[1], r3[0]);
        double da = a3 - a1;
        while (da >  M_PI) da -= 2.0 * M_PI;
        while (da < -M_PI) da += 2.0 * M_PI; // green for the arc
    glBegin(GL_LINE_STRIP);
    for (int i = 0; i <= num_segments; ++i) {
        double t = static_cast<double>(i) / num_segments;
        
        double current_angle = a1 + t * da;
        double x = m_p2->m_Position[0] + arc_radius * cos(current_angle);
        double y = m_p2->m_Position[1] + arc_radius * sin(current_angle);
        glVertex2f(x, y);
    }
    glEnd();
}