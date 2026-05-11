#pragma once
#include "Force.h"
#include "Particle.h"
// ks is the stiffness of the spring
// kd is the dumpigq of the spring
class Angularspringforce : public Force{
public:
    Angularspringforce(Particle* p1, Particle* p2, Particle* p3, double rest_angle ,double ks , double kd);
    void apply() override;
    void draw() override;
private:
   Particle*  const m_p1; // the end point of string
   Particle*  const m_p2; // the centre 
   Particle*  const m_p3; // also endpoint 
   double const  m_rest_angle;  // must be  straight so 0 or 180 degree
   double const  m_kd;
    double const  m_ks;
};