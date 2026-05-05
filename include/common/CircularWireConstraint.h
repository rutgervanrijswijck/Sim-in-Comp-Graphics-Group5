#pragma once

#include "Particle.h"
#include "Constraint.h"

class CircularWireConstraint : public Constraint {
 public:
  CircularWireConstraint(Particle *p, const Vec2f & center, const double radius);

  void draw();
  double get_C();
  double get_Cdot();
  std::vector<Particle*> get_particles();
  std::vector<Vec2f> get_J();

 private:

  Particle * const m_p;
  Vec2f const m_center;
  double const m_radius;
};
