#pragma once

#include "Constraint.h"
#include "Force.h"
#include "Particle.h"
#include "SpringForce.h"
#include <vector>

enum IntegratorType {
	INTEGRATOR_EULER = 0,
	INTEGRATOR_MIDPOINT,
	INTEGRATOR_RK4,
	INTEGRATOR_IMPLICIT
};

struct CollisionSettings {
	CollisionSettings();

	bool enableVerticalWall;
	float verticalWallX;
	float wallRestitution;

	bool enableCircle;
	Vec2f circleCenter;
	float circleRadius;
	float circleRestitution;
};

const char *integrator_name(IntegratorType type);

void simulation_step(std::vector<Particle*> & particles,
                     const std::vector<Force*> & forces,
                     const std::vector<Constraint*> & constraints,
                     const std::vector<SpringForce*> & springs,
                     float dt,
                     IntegratorType integrator,
                     bool enableConstraints,
                     const CollisionSettings & collisions);
