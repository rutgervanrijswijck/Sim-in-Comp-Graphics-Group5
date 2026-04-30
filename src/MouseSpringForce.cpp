#include "MouseSpringForce.h"
#include <GL/glut.h>

MouseSpringForce::MouseSpringForce(double ks, double kd) :
	m_particle(0), m_mousePosition(Vec2f(0.0f, 0.0f)), m_ks(ks), m_kd(kd) {}

void MouseSpringForce::setMousePosition(const Vec2f & position)
{
	m_mousePosition = position;
}

void MouseSpringForce::setParticle(Particle *p)
{
	m_particle = p;
}

void MouseSpringForce::clearParticle()
{
	m_particle = 0;
}

void MouseSpringForce::apply()
{
	if (!m_particle) {
		return;
	}

	Vec2f displacement = m_particle->m_Position - m_mousePosition;
	Vec2f force = (float)(-m_ks) * displacement - (float)m_kd * m_particle->m_Velocity;
	m_particle->addForce(force);
}

void MouseSpringForce::draw()
{
	if (!isEnabled() || !m_particle) {
		return;
	}

	glBegin(GL_LINES);
	glColor3f(1.0f, 0.95f, 0.25f);
	glVertex2f(m_mousePosition[0], m_mousePosition[1]);
	glVertex2f(m_particle->m_Position[0], m_particle->m_Position[1]);
	glEnd();
}
