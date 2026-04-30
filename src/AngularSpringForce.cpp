#include "AngularSpringForce.h"
#include <GL/glut.h>
#include <math.h>

static double cross2(const Vec2f & a, const Vec2f & b)
{
	return a[0] * b[1] - a[1] * b[0];
}

static Vec2f ccwPerp(const Vec2f & v)
{
	return Vec2f(-v[1], v[0]);
}

static double wrapAngle(double angle)
{
	while (angle > M_PI) {
		angle -= 2.0 * M_PI;
	}
	while (angle < -M_PI) {
		angle += 2.0 * M_PI;
	}
	return angle;
}

AngularSpringForce::AngularSpringForce(Particle *p1, Particle *p2, Particle *p3,
                                       double restAngle, double ks, double kd) :
	m_p1(p1), m_p2(p2), m_p3(p3),
	m_restAngle(restAngle), m_ks(ks), m_kd(kd) {}

void AngularSpringForce::apply()
{
	Vec2f a = m_p1->m_Position - m_p2->m_Position;
	Vec2f b = m_p3->m_Position - m_p2->m_Position;
	double lenA2 = a * a;
	double lenB2 = b * b;
	if (lenA2 < 1e-9 || lenB2 < 1e-9) {
		return;
	}

	double theta = atan2(cross2(a, b), a * b);
	double thetaError = wrapAngle(theta - m_restAngle);

	Vec2f grad1 = -ccwPerp(a) / lenA2;
	Vec2f grad3 = ccwPerp(b) / lenB2;
	Vec2f grad2 = -(grad1 + grad3);

	double thetaDot =
		(grad1 * m_p1->m_Velocity) +
		(grad2 * m_p2->m_Velocity) +
		(grad3 * m_p3->m_Velocity);
	double magnitude = -m_ks * thetaError - m_kd * thetaDot;

	m_p1->addForce((float)magnitude * grad1);
	m_p2->addForce((float)magnitude * grad2);
	m_p3->addForce((float)magnitude * grad3);
}

void AngularSpringForce::draw()
{
	if (!isEnabled()) {
		return;
	}

	glBegin(GL_LINE_STRIP);
	glColor3f(1.0f, 0.45f, 0.1f);
	glVertex2f(m_p1->m_Position[0], m_p1->m_Position[1]);
	glVertex2f(m_p2->m_Position[0], m_p2->m_Position[1]);
	glVertex2f(m_p3->m_Position[0], m_p3->m_Position[1]);
	glEnd();
}
