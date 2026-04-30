#pragma once

class Force {
public:
    Force() : m_enabled(true) {}
    virtual void apply() = 0;
    virtual void draw() {}

    void setEnabled(bool enabled) { m_enabled = enabled; }
    bool isEnabled() const { return m_enabled; }
    
    virtual ~Force() {}

private:
    bool m_enabled;
};
