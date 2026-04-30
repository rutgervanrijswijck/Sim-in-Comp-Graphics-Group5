#pragma once
class Constraint {
public:
    virtual float getC() = 0;   // constraint value
    virtual float getCdot() = 0;   // constraint derivative
    virtual void  getJ(...) = 0;   // Jacobian row
    virtual void  getJdot(...) = 0;  // Jacobian dot row
    virtual void  draw() {}
};