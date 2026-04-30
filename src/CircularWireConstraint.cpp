#include "CircularWireConstraint.h"
#include <GL/glut.h>
#include <math.h>

#define PI 3.1415926535897932384626433832795

static void draw_circle(const Vec2f & vect, float radius)
{
	glBegin(GL_LINE_LOOP);
	glColor3f(0.0,1.0,0.0); 
	for (int i=0; i<360; i=i+18)
	{
		float degInRad = i*PI/180;
		glVertex2f(vect[0]+cos(degInRad)*radius,vect[1]+sin(degInRad)*radius);
	}
	glEnd();
}

CircularWireConstraint::CircularWireConstraint(Particle *p, const Vec2f & center, const double radius) :
	m_p(p), m_center(center), m_radius(radius) {}

double CircularWireConstraint::value() const
{
	Vec2f delta = m_p->m_Position - m_center;
	return (delta * delta) - m_radius * m_radius;
}

void CircularWireConstraint::projectPosition(float stiffness)
{
	if (m_p->m_Fixed) {
		return;
	}

	Vec2f delta = m_p->m_Position - m_center;
	double lengthSquared = delta * delta;
	if (lengthSquared < 1e-12) {
		m_p->m_Position = m_center + Vec2f((float)m_radius, 0.0f);
		return;
	}

	double c = lengthSquared - m_radius * m_radius;
	Vec2f correction = (float)(stiffness * c / (2.0 * lengthSquared)) * delta;
	m_p->m_Position -= correction;
}

void CircularWireConstraint::projectVelocity()
{
	if (m_p->m_Fixed) {
		return;
	}

	Vec2f delta = m_p->m_Position - m_center;
	double lengthSquared = delta * delta;
	if (lengthSquared < 1e-12) {
		return;
	}

	Vec2f direction = delta / sqrt(lengthSquared);
	double radialVelocity = m_p->m_Velocity * direction;
	m_p->m_Velocity -= (float)radialVelocity * direction;
}

void CircularWireConstraint::draw()
{
	if (!isEnabled()) {
		return;
	}
	draw_circle(m_center, m_radius);
}
