#pragma once

#include "Particle.h"
#include <vector>

class Force {
public:
	virtual void apply() = 0;
	virtual void draw() = 0;

	virtual ~Force() {}
};