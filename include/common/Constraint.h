#pragma once

class Constraint {
public:
	Constraint() : m_enabled(true) {}
	virtual ~Constraint() {}

	virtual double value() const = 0;
	virtual void projectPosition(float stiffness = 1.0f) = 0;
	virtual void projectVelocity() = 0;
	virtual void draw() = 0;

	void setEnabled(bool enabled) { m_enabled = enabled; }
	bool isEnabled() const { return m_enabled; }

private:
	bool m_enabled;
};
