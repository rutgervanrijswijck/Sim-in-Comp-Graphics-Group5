#include "SpringForce.h"
#include <GL/glut.h>
#include <math.h>

SpringForce::SpringForce(Particle *p1, Particle * p2, double dist, double ks, double kd) :
  m_p1(p1), m_p2(p2), m_dist(dist), m_ks(ks), m_kd(kd) {}

void SpringForce::apply()
{
  Vec2f delta = m_p1->m_Position - m_p2->m_Position;
  double length = sqrt(delta * delta);
  if (length < 1e-7) {
    return;
  }

  Vec2f direction = delta / length;
  Vec2f relativeVelocity = m_p1->m_Velocity - m_p2->m_Velocity;
  double stretch = length - m_dist;
  double damping = relativeVelocity * direction;
  Vec2f force = (-m_ks * stretch - m_kd * damping) * direction;

  m_p1->addForce(force);
  m_p2->addForce(-force);
}

void SpringForce::draw()
{
  if (!isEnabled()) {
    return;
  }
  glBegin( GL_LINES );
  glColor3f(0.6, 0.7, 0.8);
  glVertex2f( m_p1->m_Position[0], m_p1->m_Position[1] );
  glColor3f(0.6, 0.7, 0.8);
  glVertex2f( m_p2->m_Position[0], m_p2->m_Position[1] );
  glEnd();
}
