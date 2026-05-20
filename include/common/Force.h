#pragma once

#include "Particle.h"
#include <vector>

class Force {
public:
	virtual void apply() = 0;
	virtual void draw() = 0;
	//for implicit integration
      virtual void applyImplicit(double* v_in, double* out,float h,
	     const std::vector<Particle*>& particles) {} // only needed for implicit integration, default to do nothing
	
	virtual void applyJacobian(double* v_in, double* out,float h,
	     const std::vector<Particle*>& particles) {} // only needed for implicit integration, default to do nothing
		 virtual ~Force() {}
};