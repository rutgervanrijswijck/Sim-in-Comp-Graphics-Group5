#include "RodConstraint.h"
#include <GL/glut.h>
#include <vector>

RodConstraint::RodConstraint(Particle *p1, Particle * p2, double dist) :
  m_p1(p1), m_p2(p2), m_dist(dist) {}

void RodConstraint::draw()
{
  glBegin( GL_LINES );
  glColor3f(0.8, 0.7, 0.6);
  glVertex2f( m_p1->m_Position[0], m_p1->m_Position[1] );   
  glColor3f(0.8, 0.7, 0.6);
  glVertex2f( m_p2->m_Position[0], m_p2->m_Position[1] );
  glEnd();

}

double RodConstraint::get_C() {
    double dx = m_p1->m_Position[0] - m_p2->m_Position[0];
    double dy = m_p1->m_Position[1] - m_p2->m_Position[1];
    return (dx * dx + dy * dy) - (m_dist * m_dist);
}

double RodConstraint::get_Cdot() {
    Vec2f dp = m_p1->m_Position - m_p2->m_Position;
    Vec2f dv = m_p1->m_Velocity - m_p2->m_Velocity;
    return 2.0 * (dp[0] * dv[0] + dp[1] * dv[1]);
}

std::vector<Particle*> RodConstraint::get_particles() {
    std::vector<Particle*> p;
    p.push_back(m_p1);
    p.push_back(m_p2);
    return p;
}

std::vector<Vec2f> RodConstraint::get_J() {
    std::vector<Vec2f> j;
    double dx = m_p1->m_Position[0] - m_p2->m_Position[0];
    double dy = m_p1->m_Position[1] - m_p2->m_Position[1];
    j.push_back(Vec2f(  2* dx,2* dy));    // Particle 1
    j.push_back(Vec2f(  -2* dx,  -2* dy));  // Particle 2 
    return j;
}
