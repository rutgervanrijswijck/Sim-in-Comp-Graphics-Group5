#include "Particle.h"
#include <GL/glut.h>

Particle::Particle(const Vec2f & ConstructPos, float mass) :
	m_ConstructPos(ConstructPos),
	m_Position(Vec2f(0.0, 0.0)),
	m_Velocity(Vec2f(0.0, 0.0)),
	m_Force(Vec2f(0.0, 0.0)),
	m_Mass(mass),
	m_Fixed(false)
{
	reset();
}

Particle::~Particle(void)
{
}

void Particle::reset()
{
	m_Position = m_ConstructPos;
	m_Velocity = Vec2f(0.0, 0.0);
	m_Force = Vec2f(0.0, 0.0);
}

void Particle::clearForce()
{
	m_Force = Vec2f(0.0, 0.0);
}

void Particle::addForce(const Vec2f & force)
{
	if (!m_Fixed) {
		m_Force += force;
	}
}

void Particle::draw()
{
	const double h = 0.03;
	if (m_Fixed) {
		glColor3f(1.f, 0.45f, 0.25f);
	} else {
		glColor3f(1.f, 1.f, 1.f);
	}
	glBegin(GL_QUADS);
	glVertex2f(m_Position[0]-h/2.0, m_Position[1]-h/2.0);
	glVertex2f(m_Position[0]+h/2.0, m_Position[1]-h/2.0);
	glVertex2f(m_Position[0]+h/2.0, m_Position[1]+h/2.0);
	glVertex2f(m_Position[0]-h/2.0, m_Position[1]+h/2.0);
	glEnd();
}
