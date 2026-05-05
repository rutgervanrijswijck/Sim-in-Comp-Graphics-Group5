#include "CircularWireConstraint.h"
#include <GL/glut.h>
#include <vector>

#define PI 3.1415926535897932384626433832795

CircularWireConstraint::CircularWireConstraint(Particle* p, const Vec2f& center, const double radius) :
    m_p(p), m_center(center), m_radius(radius) {
}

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

void CircularWireConstraint::draw()
{
	draw_circle(m_center, m_radius);
}

double CircularWireConstraint::get_C() {
    double dx = m_p->m_Position[0] - m_center[0];
    double dy = m_p->m_Position[1] - m_center[1];
    return (dx * dx + dy * dy) - (m_radius * m_radius);
}

double CircularWireConstraint::get_Cdot() {
    double dx = m_p->m_Position[0] - m_center[0];
    double dy = m_p->m_Position[1] - m_center[1];
    return 2.0 * dx * m_p->m_Velocity[0] + 2.0 * dy * m_p->m_Velocity[1];
}

std::vector<Particle*> CircularWireConstraint::get_particles() {
    std::vector<Particle*> p;
    p.push_back(m_p);
    return p;
}

std::vector<Vec2f> CircularWireConstraint::get_J() {
    std::vector<Vec2f> j;
    double dx = m_p->m_Position[0] - m_center[0];
    double dy = m_p->m_Position[1] - m_center[1];
    j.push_back(Vec2f(2.0 * dx, 2.0 * dy));
    return j;
}