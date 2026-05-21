#include "RodConstraint.h"
#include <GL/glut.h>
#include <cmath>
#include <stdio.h>

int g_rod_formulation = 1;

RodConstraint::RodConstraint(Particle* p1, Particle* p2, double dist) :
    m_p1(p1), m_p2(p2), m_dist(dist) {
}

void RodConstraint::draw() {
    glBegin(GL_LINES);
    glColor3f(0.8, 0.7, 0.6);
    glVertex2f(m_p1->m_Position[0], m_p1->m_Position[1]);
    glColor3f(0.8, 0.7, 0.6);
    glVertex2f(m_p2->m_Position[0], m_p2->m_Position[1]);
    glEnd();
}

double RodConstraint::get_C() {
    Vec2f diff = m_p1->m_Position - m_p2->m_Position;

    if (g_rod_formulation == 1) {
        double dist_sq = diff[0] * diff[0] + diff[1] * diff[1];
        return (dist_sq - m_dist * m_dist);
    }
    else {
        double dist = sqrt(diff[0] * diff[0] + diff[1] * diff[1]);
        if (dist < 1e-6) dist = 1e-6;
        return (dist - m_dist);
    }
}

double RodConstraint::get_Cdot() {
    Vec2f diff = m_p1->m_Position - m_p2->m_Position;
    Vec2f v_diff = m_p1->m_Velocity - m_p2->m_Velocity;

    if (g_rod_formulation == 1) {
        return 2.0 * (diff[0] * v_diff[0] + diff[1] * v_diff[1]);
    }
    else {
        double dist = sqrt(diff[0] * diff[0] + diff[1] * diff[1]);
        if (dist < 1e-6) return 0.0;
        return (diff[0] * v_diff[0] + diff[1] * v_diff[1]) / dist;
    }
}


std::vector<Particle*> RodConstraint::get_particles() {
    return { m_p1, m_p2 };
}

std::vector<Vec2f> RodConstraint::get_J() {
    Vec2f diff = m_p1->m_Position - m_p2->m_Position;

    if (g_rod_formulation == 1) {
        return { diff * 2.0f, diff * -2.0f };
    }
    else {
        double dist = sqrt(diff[0] * diff[0] + diff[1] * diff[1]);
        if (dist < 1e-6) return { Vec2f(0.0f, 0.0f), Vec2f(0.0f, 0.0f) }; 

        Vec2f dir = diff / dist;
        return { dir, dir * -1.0f };
    }
}