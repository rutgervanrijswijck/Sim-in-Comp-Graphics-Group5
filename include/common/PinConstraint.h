#pragma once

#include "Constraint.h"
#include "Particle.h"

class PinConstraint : public Constraint {
public:
	PinConstraint(Particle *p, const Vec2f & anchor);

	double value() const;
	void projectPosition(float stiffness = 1.0f);
	void projectVelocity();
	void draw();

private:
	Particle * const m_p;
	Vec2f const m_anchor;
};
