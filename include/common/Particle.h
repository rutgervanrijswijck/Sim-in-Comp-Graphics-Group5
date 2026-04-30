#pragma once

#include <gfx/vec2.h>

class Particle
{
public:

	Particle(const Vec2f & ConstructPos, float mass = 1.0f);
	virtual ~Particle(void);

	void reset();
	void clearForce();
	void addForce(const Vec2f & force);
	void draw();

	Vec2f m_ConstructPos;
	Vec2f m_Position;
	Vec2f m_Velocity;
	Vec2f m_Force;
	float m_Mass;
	bool m_Fixed;
};
