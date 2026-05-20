#include "SpringForce.h"
#include "Particle.h"
#include "Force.h"
#include <GL/glut.h>

SpringForce::SpringForce(Particle *p1, Particle * p2, double dist, double ks, double kd) :
  m_p1(p1), m_p2(p2), m_dist(dist), m_ks(ks), m_kd(kd) {}

void SpringForce::draw()
{
  glBegin( GL_LINES );
  glColor3f(0.6, 0.7, 0.8);
  glVertex2f( m_p1->m_Position[0], m_p1->m_Position[1] );
  glColor3f(0.6, 0.7, 0.8);
  glVertex2f( m_p2->m_Position[0], m_p2->m_Position[1] );
  glEnd();
}

void SpringForce::apply() {
    Vec2f l = m_p1->m_Position - m_p2->m_Position;

    float l_length = sqrt(l[0] * l[0] + l[1] * l[1]);

    if (l_length > 0.00001f) {

        Vec2f v = m_p1->m_Velocity - m_p2->m_Velocity;
            
        float v_dot_l = v[0] * l[0] + v[1] * l[1];

        float f_scalar = -(m_ks * (l_length - m_dist) + m_kd * (v_dot_l / l_length));

        Vec2f force = (l / l_length) * f_scalar;

        m_p1->m_Force += force;
        m_p2->m_Force -= force;
    }
}
// SpringForce.cpp — add these helpers and methods
static int find_index(const std::vector<Particle*>& v, Particle* p) {
    for (size_t i = 0; i < v.size(); i++) if (v[i] == p) return (int)i;
    return -1;
}

// Computes the 2x2 spring Jacobian K and damping Jacobian D
static void compute_blocks(const Vec2f& l, double len, double rest,
                           double ks, double kd,
                           double K[2][2], double D[2][2]) {
    double lx = l[0] / len, ly = l[1] / len;       // ℓ̂
    double ox = lx*lx, oy = ly*ly, oxy = lx*ly;    // ℓ̂·ℓ̂ᵀ entries
    double frac = 1.0 - rest / len;                // (1 − L/|ℓ|)
    // K = -ks · [ ℓ̂·ℓ̂ᵀ + frac · (I − ℓ̂·ℓ̂ᵀ) ]
    K[0][0] = -ks * (ox  + frac * (1.0 - ox));
    K[1][1] = -ks * (oy  + frac * (1.0 - oy));
    K[0][1] = K[1][0] = -ks * (oxy - frac * oxy);
    // D = -kd · ℓ̂·ℓ̂ᵀ
    D[0][0] = -kd * ox;
    D[1][1] = -kd * oy;
    D[0][1] = D[1][0] = -kd * oxy;
}

void SpringForce::applyImplicit(double* v_in, double* out, float h,
                                const std::vector<Particle*>& particles) {
    int i = find_index(particles, m_p1);
    int j = find_index(particles, m_p2);
    if (i < 0 || j < 0) return;

    Vec2f l = m_p1->m_Position - m_p2->m_Position;
    double len = sqrt(l[0]*l[0] + l[1]*l[1]);
    if (len < 1e-9) return;

    double K[2][2], D[2][2];
    compute_blocks(l, len, m_dist, m_ks, m_kd, K, D);

    // Coefficient blocks: a = h²·K + h·D    (signs in K,D are already negative)
    double a00 = h*h*K[0][0] + h*D[0][0];
    double a01 = h*h*K[0][1] + h*D[0][1];
    double a11 = h*h*K[1][1] + h*D[1][1];

    double dvx = v_in[2*i]   - v_in[2*j];
    double dvy = v_in[2*i+1] - v_in[2*j+1];

    double tx = a00*dvx + a01*dvy;
    double ty = a01*dvx + a11*dvy;

    // out_i += a · (v_i − v_j)   ;   out_j -= a · (v_i − v_j)
    out[2*i]   += tx;
    out[2*i+1] += ty;
    out[2*j]   -= tx;
    out[2*j+1] -= ty;
}

void SpringForce::applyJacobian(double* v_in, double* out, float h,
                                        const std::vector<Particle*>& particles) {
    // Same as above but only the h²·K part, used for the b vector.
    int i = find_index(particles, m_p1);
    int j = find_index(particles, m_p2);
    if (i < 0 || j < 0) return;

    Vec2f l = m_p1->m_Position - m_p2->m_Position;
    double len = sqrt(l[0]*l[0] + l[1]*l[1]);
    if (len < 1e-9) return;

    double K[2][2], D[2][2];
    compute_blocks(l, len, m_dist, m_ks, m_kd, K, D);

    double a00 = h*h*K[0][0], a01 = h*h*K[0][1], a11 = h*h*K[1][1];

    double dvx = v_in[2*i]   - v_in[2*j];
    double dvy = v_in[2*i+1] - v_in[2*j+1];

    double tx = a00*dvx + a01*dvy;
    double ty = a01*dvx + a11*dvy;

    out[2*i]   += tx;  out[2*i+1] += ty;
    out[2*j]   -= tx;  out[2*j+1] -= ty;
}