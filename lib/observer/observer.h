#pragma once

#include <Eigen/Dense>
#include <cstdint>

#include "mbed.h"

#define N 3      // number of states
#define N_meas 1 // number of measurements

using namespace Eigen;

class observer
{
public:
    observer() {};       // default constructor
    observer(float);     // constructor
    virtual ~observer(); // destructor

    Matrix<float, N, 1> do_step(float, float); // update the estimated state
    Matrix<float, N, 1> get_x_obsv();          // return the estimated state

private:
    float m_Ts;
    Matrix<float, N, N> m_A;
    Matrix<float, N, 1> m_B;
    Matrix<float, N_meas, N> m_C;
    Matrix<float, N, N_meas> m_H;
    Matrix<float, N, 1> m_dxdt_hat, m_x_hat;

    void init();
    void integrate_states();
};
