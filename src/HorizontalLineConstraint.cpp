#include "HorizontalLineConstraint.h"
#include <GL/glut.h>

HorizontalLineConstraint::HorizontalLineConstraint(Particle *p, float y, float minX, float maxX) :
	m_p(p), m_y(y), m_minX(minX), m_maxX(maxX) {}

double HorizontalLineConstraint::value() const
{
	return m_p->m_Position[1] - m_y;
}

void HorizontalLineConstraint::projectPosition(float stiffness)
{
	if (m_p->m_Fixed) {
		return;
	}

	m_p->m_Position[1] += stiffness * (m_y - m_p->m_Position[1]);
	if (m_p->m_Position[0] < m_minX) {
		m_p->m_Position[0] = m_minX;
	}
	if (m_p->m_Position[0] > m_maxX) {
		m_p->m_Position[0] = m_maxX;
	}
}

void HorizontalLineConstraint::projectVelocity()
{
	m_p->m_Velocity[1] = 0.0f;
	if ((m_p->m_Position[0] <= m_minX && m_p->m_Velocity[0] < 0.0f) ||
	    (m_p->m_Position[0] >= m_maxX && m_p->m_Velocity[0] > 0.0f)) {
		m_p->m_Velocity[0] = 0.0f;
	}
}

void HorizontalLineConstraint::draw()
{
	if (!isEnabled()) {
		return;
	}

	glBegin(GL_LINES);
	glColor3f(0.35f, 0.9f, 0.95f);
	glVertex2f(m_minX, m_y);
	glVertex2f(m_maxX, m_y);
	glEnd();
}
