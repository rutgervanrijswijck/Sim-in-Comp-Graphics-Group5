#include "RodConstraint.h"
#include <GL/glut.h>
#include <math.h>

RodConstraint::RodConstraint(Particle *p1, Particle * p2, double dist, bool useSqrtForm) :
  m_p1(p1), m_p2(p2), m_dist(dist), m_useSqrtForm(useSqrtForm) {}

double RodConstraint::value() const
{
  Vec2f delta = m_p1->m_Position - m_p2->m_Position;
  double lengthSquared = delta * delta;
  if (m_useSqrtForm) {
    return sqrt(lengthSquared) - m_dist;
  }
  return lengthSquared - m_dist * m_dist;
}

void RodConstraint::projectPosition(float stiffness)
{
  Vec2f delta = m_p1->m_Position - m_p2->m_Position;
  double lengthSquared = delta * delta;
  if (lengthSquared < 1e-12) {
    return;
  }

  double invMass1 = m_p1->m_Fixed ? 0.0 : 1.0 / m_p1->m_Mass;
  double invMass2 = m_p2->m_Fixed ? 0.0 : 1.0 / m_p2->m_Mass;
  double invMassSum = invMass1 + invMass2;
  if (invMassSum <= 0.0) {
    return;
  }

  if (m_useSqrtForm) {
    double length = sqrt(lengthSquared);
    Vec2f direction = delta / length;
    double c = length - m_dist;
    Vec2f correction = (float)(stiffness * c / invMassSum) * direction;
    m_p1->m_Position -= (float)invMass1 * correction;
    m_p2->m_Position += (float)invMass2 * correction;
  } else {
    double c = lengthSquared - m_dist * m_dist;
    Vec2f correction = (float)(stiffness * c / (2.0 * lengthSquared * invMassSum)) * delta;
    m_p1->m_Position -= (float)invMass1 * correction;
    m_p2->m_Position += (float)invMass2 * correction;
  }
}

void RodConstraint::projectVelocity()
{
  Vec2f delta = m_p1->m_Position - m_p2->m_Position;
  double lengthSquared = delta * delta;
  if (lengthSquared < 1e-12) {
    return;
  }

  double invMass1 = m_p1->m_Fixed ? 0.0 : 1.0 / m_p1->m_Mass;
  double invMass2 = m_p2->m_Fixed ? 0.0 : 1.0 / m_p2->m_Mass;
  double invMassSum = invMass1 + invMass2;
  if (invMassSum <= 0.0) {
    return;
  }

  Vec2f direction = delta / sqrt(lengthSquared);
  double cDot = (m_p1->m_Velocity - m_p2->m_Velocity) * direction;
  Vec2f correction = (float)(cDot / invMassSum) * direction;
  m_p1->m_Velocity -= (float)invMass1 * correction;
  m_p2->m_Velocity += (float)invMass2 * correction;
}

void RodConstraint::draw()
{
  if (!isEnabled()) {
    return;
  }
  glBegin( GL_LINES );
  if (m_useSqrtForm) {
    glColor3f(0.95f, 0.85f, 0.35f);
  } else {
    glColor3f(0.8f, 0.7f, 0.6f);
  }
  glVertex2f( m_p1->m_Position[0], m_p1->m_Position[1] );
  if (m_useSqrtForm) {
    glColor3f(0.95f, 0.85f, 0.35f);
  } else {
    glColor3f(0.8f, 0.7f, 0.6f);
  }
  glVertex2f( m_p2->m_Position[0], m_p2->m_Position[1] );
  glEnd();

}
