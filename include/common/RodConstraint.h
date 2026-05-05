#pragma once

#include "Particle.h"
#include "Constraint.h"

class RodConstraint : public Constraint{
 public:
  RodConstraint(Particle *p1, Particle * p2, double dist);

  void draw();
  double get_C();
  double get_Cdot();
  std::vector<Particle*> get_particles();
  std::vector<Vec2f> get_J();

 private:

  Particle * const m_p1;
  Particle * const m_p2;
  double const m_dist;
};
