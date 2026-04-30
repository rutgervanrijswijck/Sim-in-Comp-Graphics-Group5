#pragma once

#include "Constraint.h"
#include "Particle.h"

class CircularWireConstraint : public Constraint {
 public:
  CircularWireConstraint(Particle *p, const Vec2f & center, const double radius);

  double value() const;
  void projectPosition(float stiffness = 1.0f);
  void projectVelocity();
  void draw();

 private:

  Particle * const m_p;
  Vec2f const m_center;
  double const m_radius;
};
