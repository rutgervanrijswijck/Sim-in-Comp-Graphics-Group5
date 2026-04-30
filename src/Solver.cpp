#include "Solver.h"
#include "linearSolver.h"

#include <map>
#include <math.h>
#include <string.h>

CollisionSettings::CollisionSettings() :
	enableVerticalWall(false),
	verticalWallX(0.75f),
	wallRestitution(0.35f),
	enableCircle(false),
	circleCenter(Vec2f(0.0f, 0.0f)),
	circleRadius(0.2f),
	circleRestitution(0.25f) {}

const char *integrator_name(IntegratorType type)
{
	switch (type) {
	case INTEGRATOR_EULER:
		return "Euler";
	case INTEGRATOR_MIDPOINT:
		return "Midpoint";
	case INTEGRATOR_RK4:
		return "Runge-Kutta 4";
	case INTEGRATOR_IMPLICIT:
		return "Implicit CG";
	default:
		return "Unknown";
	}
}

static void readState(const std::vector<Particle*> & particles,
                      std::vector<Vec2f> & positions,
                      std::vector<Vec2f> & velocities)
{
	positions.resize(particles.size());
	velocities.resize(particles.size());
	for (int i = 0; i < particles.size(); ++i) {
		positions[i] = particles[i]->m_Position;
		velocities[i] = particles[i]->m_Velocity;
	}
}

static void computeAccelerations(std::vector<Particle*> & particles,
                                 const std::vector<Force*> & forces,
                                 std::vector<Vec2f> & accelerations)
{
	accelerations.resize(particles.size());
	for (int i = 0; i < particles.size(); ++i) {
		particles[i]->clearForce();
	}

	for (int i = 0; i < forces.size(); ++i) {
		if (forces[i]->isEnabled()) {
			forces[i]->apply();
		}
	}

	for (int i = 0; i < particles.size(); ++i) {
		if (particles[i]->m_Fixed) {
			accelerations[i] = Vec2f(0.0f, 0.0f);
		} else {
			accelerations[i] = particles[i]->m_Force / particles[i]->m_Mass;
		}
	}
}

static void integrateEuler(std::vector<Particle*> & particles,
                           const std::vector<Force*> & forces,
                           float dt)
{
	std::vector<Vec2f> x0, v0, a0;
	readState(particles, x0, v0);
	computeAccelerations(particles, forces, a0);

	for (int i = 0; i < particles.size(); ++i) {
		if (particles[i]->m_Fixed) {
			continue;
		}
		particles[i]->m_Position = x0[i] + dt * v0[i];
		particles[i]->m_Velocity = v0[i] + dt * a0[i];
	}
}

static void integrateMidpoint(std::vector<Particle*> & particles,
                              const std::vector<Force*> & forces,
                              float dt)
{
	std::vector<Vec2f> x0, v0, a0, amid;
	readState(particles, x0, v0);
	computeAccelerations(particles, forces, a0);

	for (int i = 0; i < particles.size(); ++i) {
		if (!particles[i]->m_Fixed) {
			particles[i]->m_Position = x0[i] + 0.5f * dt * v0[i];
			particles[i]->m_Velocity = v0[i] + 0.5f * dt * a0[i];
		}
	}
	computeAccelerations(particles, forces, amid);

	for (int i = 0; i < particles.size(); ++i) {
		if (particles[i]->m_Fixed) {
			particles[i]->m_Position = x0[i];
			particles[i]->m_Velocity = v0[i];
			continue;
		}
		Vec2f midVelocity = v0[i] + 0.5f * dt * a0[i];
		particles[i]->m_Position = x0[i] + dt * midVelocity;
		particles[i]->m_Velocity = v0[i] + dt * amid[i];
	}
}

static void integrateRK4(std::vector<Particle*> & particles,
                         const std::vector<Force*> & forces,
                         float dt)
{
	std::vector<Vec2f> x0, v0;
	std::vector<Vec2f> k1x, k1v, k2x, k2v, k3x, k3v, k4x, k4v;
	readState(particles, x0, v0);

	computeAccelerations(particles, forces, k1v);
	k1x = v0;

	for (int i = 0; i < particles.size(); ++i) {
		if (!particles[i]->m_Fixed) {
			particles[i]->m_Position = x0[i] + 0.5f * dt * k1x[i];
			particles[i]->m_Velocity = v0[i] + 0.5f * dt * k1v[i];
		}
	}
	computeAccelerations(particles, forces, k2v);
	k2x.resize(particles.size());
	for (int i = 0; i < particles.size(); ++i) {
		k2x[i] = particles[i]->m_Velocity;
	}

	for (int i = 0; i < particles.size(); ++i) {
		if (!particles[i]->m_Fixed) {
			particles[i]->m_Position = x0[i] + 0.5f * dt * k2x[i];
			particles[i]->m_Velocity = v0[i] + 0.5f * dt * k2v[i];
		}
	}
	computeAccelerations(particles, forces, k3v);
	k3x.resize(particles.size());
	for (int i = 0; i < particles.size(); ++i) {
		k3x[i] = particles[i]->m_Velocity;
	}

	for (int i = 0; i < particles.size(); ++i) {
		if (!particles[i]->m_Fixed) {
			particles[i]->m_Position = x0[i] + dt * k3x[i];
			particles[i]->m_Velocity = v0[i] + dt * k3v[i];
		}
	}
	computeAccelerations(particles, forces, k4v);
	k4x.resize(particles.size());
	for (int i = 0; i < particles.size(); ++i) {
		k4x[i] = particles[i]->m_Velocity;
	}

	for (int i = 0; i < particles.size(); ++i) {
		if (particles[i]->m_Fixed) {
			particles[i]->m_Position = x0[i];
			particles[i]->m_Velocity = v0[i];
			continue;
		}
		particles[i]->m_Position =
			x0[i] + (dt / 6.0f) * (k1x[i] + 2.0f * k2x[i] + 2.0f * k3x[i] + k4x[i]);
		particles[i]->m_Velocity =
			v0[i] + (dt / 6.0f) * (k1v[i] + 2.0f * k2v[i] + 2.0f * k3v[i] + k4v[i]);
	}
}

class SpringImplicitMatrix : public implicitMatrix
{
public:
	SpringImplicitMatrix(const std::vector<Particle*> & particles,
	                     const std::vector<SpringForce*> & springs,
	                     float dt) :
		m_particles(particles), m_springs(springs), m_dt(dt)
	{
		for (int i = 0; i < particles.size(); ++i) {
			m_index[particles[i]] = i;
		}
	}

	void matVecMult(double x[], double r[])
	{
		const int n = (int)m_particles.size() * 2;
		for (int i = 0; i < n; ++i) {
			r[i] = 0.0;
		}

		for (int i = 0; i < m_particles.size(); ++i) {
			if (m_particles[i]->m_Fixed) {
				r[2 * i] += x[2 * i];
				r[2 * i + 1] += x[2 * i + 1];
			} else {
				r[2 * i] += m_particles[i]->m_Mass * x[2 * i];
				r[2 * i + 1] += m_particles[i]->m_Mass * x[2 * i + 1];
			}
		}

		for (int s = 0; s < m_springs.size(); ++s) {
			if (!m_springs[s]->isEnabled()) {
				continue;
			}
			int i = m_index[m_springs[s]->p1()];
			int j = m_index[m_springs[s]->p2()];
			double weight = m_dt * m_dt * m_springs[s]->stiffness() +
			                m_dt * m_springs[s]->damping();

			for (int axis = 0; axis < 2; ++axis) {
				double diff = x[2 * i + axis] - x[2 * j + axis];
				r[2 * i + axis] += weight * diff;
				r[2 * j + axis] -= weight * diff;
			}
		}
	}

private:
	const std::vector<Particle*> & m_particles;
	const std::vector<SpringForce*> & m_springs;
	float m_dt;
	std::map<Particle*, int> m_index;
};

static void integrateImplicit(std::vector<Particle*> & particles,
                              const std::vector<Force*> & forces,
                              const std::vector<SpringForce*> & springs,
                              float dt)
{
	std::vector<Vec2f> accelerations;
	computeAccelerations(particles, forces, accelerations);

	const int n = (int)particles.size() * 2;
	std::vector<double> b(n, 0.0);
	std::vector<double> deltaV(n, 0.0);
	for (int i = 0; i < particles.size(); ++i) {
		if (particles[i]->m_Fixed) {
			continue;
		}
		b[2 * i] = dt * particles[i]->m_Force[0];
		b[2 * i + 1] = dt * particles[i]->m_Force[1];
	}

	SpringImplicitMatrix matrix(particles, springs, dt);
	int steps = 80;
	ConjGrad(n, &matrix, &deltaV[0], &b[0], 1e-8, &steps);

	for (int i = 0; i < particles.size(); ++i) {
		if (particles[i]->m_Fixed) {
			continue;
		}
		particles[i]->m_Velocity[0] += (float)deltaV[2 * i];
		particles[i]->m_Velocity[1] += (float)deltaV[2 * i + 1];
		particles[i]->m_Position += dt * particles[i]->m_Velocity;
	}
}

static void enforceConstraints(const std::vector<Constraint*> & constraints,
                               bool enableConstraints)
{
	if (!enableConstraints) {
		return;
	}

	for (int iter = 0; iter < 12; ++iter) {
		for (int i = 0; i < constraints.size(); ++i) {
			if (constraints[i]->isEnabled()) {
				constraints[i]->projectPosition(1.0f);
			}
		}
	}

	for (int i = 0; i < constraints.size(); ++i) {
		if (constraints[i]->isEnabled()) {
			constraints[i]->projectVelocity();
		}
	}
}

static void applyCollisions(std::vector<Particle*> & particles,
                            const CollisionSettings & collisions)
{
	if (collisions.enableVerticalWall) {
		for (int i = 0; i < particles.size(); ++i) {
			if (particles[i]->m_Position[0] > collisions.verticalWallX) {
				particles[i]->m_Position[0] = collisions.verticalWallX;
				if (particles[i]->m_Velocity[0] > 0.0f) {
					particles[i]->m_Velocity[0] =
						-collisions.wallRestitution * particles[i]->m_Velocity[0];
					particles[i]->m_Velocity[1] *= 0.9f;
				}
			}
		}
	}

	if (collisions.enableCircle) {
		for (int i = 0; i < particles.size(); ++i) {
			Vec2f delta = particles[i]->m_Position - collisions.circleCenter;
			double len2 = delta * delta;
			double r2 = collisions.circleRadius * collisions.circleRadius;
			if (len2 > 1e-12 && len2 < r2) {
				double len = sqrt(len2);
				Vec2f normal = delta / len;
				particles[i]->m_Position = collisions.circleCenter + collisions.circleRadius * normal;
				double vn = particles[i]->m_Velocity * normal;
				if (vn < 0.0) {
					particles[i]->m_Velocity -= (float)((1.0 + collisions.circleRestitution) * vn) * normal;
				}
			}
		}
	}
}

void simulation_step(std::vector<Particle*> & particles,
                     const std::vector<Force*> & forces,
                     const std::vector<Constraint*> & constraints,
                     const std::vector<SpringForce*> & springs,
                     float dt,
                     IntegratorType integrator,
                     bool enableConstraints,
                     const CollisionSettings & collisions)
{
	switch (integrator) {
	case INTEGRATOR_EULER:
		integrateEuler(particles, forces, dt);
		break;
	case INTEGRATOR_MIDPOINT:
		integrateMidpoint(particles, forces, dt);
		break;
	case INTEGRATOR_RK4:
		integrateRK4(particles, forces, dt);
		break;
	case INTEGRATOR_IMPLICIT:
		integrateImplicit(particles, forces, springs, dt);
		break;
	}

	enforceConstraints(constraints, enableConstraints);
	applyCollisions(particles, collisions);
	enforceConstraints(constraints, enableConstraints);
}
