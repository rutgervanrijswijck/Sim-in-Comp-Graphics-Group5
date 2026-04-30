#pragma once

#include "Constraint.h"
#include "Particle.h"

class RodConstraint : public Constraint {
 public:
  RodConstraint(Particle *p1, Particle * p2, double dist, bool useSqrtForm = false);

  double value() const;
  void projectPosition(float stiffness = 1.0f);
  void projectVelocity();
  void draw();
  void setUseSqrtForm(bool useSqrtForm) { m_useSqrtForm = useSqrtForm; }
  bool useSqrtForm() const { return m_useSqrtForm; }

 private:

  Particle * const m_p1;
  Particle * const m_p2;
  double const m_dist;
  bool m_useSqrtForm;
};
