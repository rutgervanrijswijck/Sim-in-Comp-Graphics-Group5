#include "SpringForce.h"
#include <GL/glut.h>

SpringForce::SpringForce(Particle *p1, Particle * p2, double dist, double ks, double kd) :
  m_p1(p1), m_p2(p2), m_dist(dist), m_ks(ks), m_kd(kd) {}

void SpringForce::draw()
{
  glBegin( GL_LINES );
  glColor3f(0.6, 0.7, 0.8);
  glVertex2f( m_p1->m_Position[0], m_p1->m_Position[1] );
  glColor3f(0.6, 0.7, 0.8);
  glVertex2f( m_p2->m_Position[0], m_p2->m_Position[1] );
  glEnd();
}

void SpringForce::apply() {
    Vec2f l = m_p1->m_Position - m_p2->m_Position;

    float l_length = sqrt(l[0] * l[0] + l[1] * l[1]);

    if (l_length > 0.00001f) {

        Vec2f v = m_p1->m_Velocity - m_p2->m_Velocity;
            
        float v_dot_l = v[0] * l[0] + v[1] * l[1];

        float f_scalar = -(m_ks * (l_length - m_dist) + m_kd * (v_dot_l / l_length));

        Vec2f force = (l / l_length) * f_scalar;

        m_p1->m_Force += force;
        m_p2->m_Force -= force;
    }
}
