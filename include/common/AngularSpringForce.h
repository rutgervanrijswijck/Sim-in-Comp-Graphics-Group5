#pragma once

#include "Force.h"
#include "Particle.h"

class AngularSpringForce : public Force {
public:
	AngularSpringForce(Particle *p1, Particle *p2, Particle *p3,
	                   double restAngle, double ks, double kd);

	void apply() override;
	void draw();

private:
	Particle * const m_p1;
	Particle * const m_p2;
	Particle * const m_p3;
	double const m_restAngle;
	double const m_ks;
	double const m_kd;
};
