#pragma once

#include "Constraint.h"
#include "Particle.h"

class HorizontalLineConstraint : public Constraint {
public:
	HorizontalLineConstraint(Particle *p, float y, float minX, float maxX);

	double value() const;
	void projectPosition(float stiffness = 1.0f);
	void projectVelocity();
	void draw();

private:
	Particle * const m_p;
	float const m_y;
	float const m_minX;
	float const m_maxX;
};
