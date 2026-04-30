#include "HorizontalForce.h"
#include <GL/glut.h>

HorizontalForce::HorizontalForce(const std::vector<Particle*> & particles, float magnitude) :
	m_particles(particles), m_magnitude(magnitude) {}

void HorizontalForce::apply()
{
	for (int i = 0; i < m_particles.size(); ++i) {
		m_particles[i]->addForce(Vec2f(m_magnitude * m_particles[i]->m_Mass, 0.0f));
	}
}

void HorizontalForce::draw()
{
	if (!isEnabled()) {
		return;
	}

	glBegin(GL_LINES);
	glColor3f(0.25f, 0.8f, 1.0f);
	glVertex2f(-0.92f, -0.84f);
	glVertex2f(-0.72f, -0.84f);
	glVertex2f(-0.72f, -0.84f);
	glVertex2f(-0.77f, -0.80f);
	glVertex2f(-0.72f, -0.84f);
	glVertex2f(-0.77f, -0.88f);
	glEnd();
}
