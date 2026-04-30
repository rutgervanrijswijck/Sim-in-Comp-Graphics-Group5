#pragma once

#include "Force.h"
#include "Particle.h"
#include <vector>

class HorizontalForce : public Force {
public:
	HorizontalForce(const std::vector<Particle*> & particles, float magnitude);

	void setMagnitude(float magnitude) { m_magnitude = magnitude; }
	void apply() override;
	void draw();

private:
	std::vector<Particle*> m_particles;
	float m_magnitude;
};
