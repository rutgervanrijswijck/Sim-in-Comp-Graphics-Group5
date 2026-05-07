#pragma once

#include "Force.h"
#include "Particle.h"
#include <vector>

class WallForce : public Force {
private:
	std::vector<Particle*> particles;
	float wall_x;
	float ks;
	float kd;
	bool is_left_wall;
public:
	WallForce(std::vector<Particle*> particles, float wall_x, float ks, float kd, bool is_left_wall);
	void apply();
	void draw();
};