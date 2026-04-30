#pragma once

#include "Force.h"
#include "Particle.h"

class MouseSpringForce : public Force {
public:
	MouseSpringForce(double ks, double kd);

	void setMousePosition(const Vec2f & position);
	void setParticle(Particle *p);
	void clearParticle();
	bool active() const { return m_particle != 0; }

	void apply() override;
	void draw();

private:
	Particle *m_particle;
	Vec2f m_mousePosition;
	double const m_ks;
	double const m_kd;
};
