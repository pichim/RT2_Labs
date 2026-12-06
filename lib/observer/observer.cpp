#include "observer.h"

// constructor for the state observer
observer::observer(float Ts)
{
    m_Ts = Ts;
    init();
}

observer::~observer() {}

// Update the estimated state for one sample
Matrix<float, N, 1> observer::do_step(float u, float y)
{
    // Compute the state derivative from the previous estimate, input and measurement
    m_dxdt_hat = (m_A - m_H * m_C) * m_x_hat + m_B * u + m_H * y;
    integrate_states();
    return m_x_hat;
}

// Return the estimated state vector
Matrix<float, N, 1> observer::get_x_obsv() { return m_x_hat; }

void observer::init()
{
    // Initialize the matrices and the state estimate
    m_A.setZero();
    m_B.setZero();
    m_C.setZero();
    m_H.setZero();
    m_dxdt_hat.setZero();
    m_x_hat.setZero();

    // Set the plant matrices and the observer gain H
    m_A << -214.915f, 70921.986f, 0.000f, -30.303f, -787.879f, 30.303f, 0.000f, 0.000f, 0.000f;
    m_B << 0.000f, 30.303f, 0.000f;
    m_C << 1.000f, 0.000f, 0.000f;
    m_H << 8133.136f, 269.244f, 13140.974f;
}

void observer::integrate_states()
{
    // Integrate the state estimate with forward Euler
    m_x_hat += m_Ts * m_dxdt_hat;
}
