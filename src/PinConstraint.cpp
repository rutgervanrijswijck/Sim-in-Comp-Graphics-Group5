#include "PinConstraint.h"
#include <GL/glut.h>

PinConstraint::PinConstraint(Particle *p, const Vec2f & anchor) :
	m_p(p), m_anchor(anchor) {}

double PinConstraint::value() const
{
	Vec2f delta = m_p->m_Position - m_anchor;
	return delta * delta;
}

void PinConstraint::projectPosition(float stiffness)
{
	if (m_p->m_Fixed) {
		return;
	}
	m_p->m_Position += stiffness * (m_anchor - m_p->m_Position);
}

void PinConstraint::projectVelocity()
{
	m_p->m_Velocity = Vec2f(0.0f, 0.0f);
}

void PinConstraint::draw()
{
	if (!isEnabled()) {
		return;
	}

	const float h = 0.035f;
	glBegin(GL_LINES);
	glColor3f(1.0f, 0.35f, 0.25f);
	glVertex2f(m_anchor[0] - h, m_anchor[1] - h);
	glVertex2f(m_anchor[0] + h, m_anchor[1] + h);
	glVertex2f(m_anchor[0] - h, m_anchor[1] + h);
	glVertex2f(m_anchor[0] + h, m_anchor[1] - h);
	glEnd();
}
