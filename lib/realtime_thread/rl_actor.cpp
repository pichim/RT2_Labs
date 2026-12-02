#include "rl_actor.h"

#include <Eigen/Dense>
#include <cmath>

#include "rl_actor_weights.h"

using namespace Eigen;

float rl_actor(float theta1, float theta_2_short, float omega1, float omega2, float previous_action)
{
    const Matrix<float, 7, 1> observation(sinf(theta1),
                                          cosf(theta1),
                                          omega1 / RL_MAX_SPEED,
                                          sinf(theta_2_short),
                                          cosf(theta_2_short),
                                          omega2 / RL_MAX_SPEED,
                                          previous_action);
    const Map<const Matrix<float, 16, 7, RowMajor>> w1(rl_w1);
    const Map<const Matrix<float, 16, 16, RowMajor>> w2(rl_w2);
    const Map<const Matrix<float, 1, 16>> w3(rl_w3);
    const Map<const Matrix<float, 16, 1>> b1(rl_b1);
    const Map<const Matrix<float, 16, 1>> b2(rl_b2);
    const Map<const Matrix<float, 7, 1>> reflection(rl_reflection);

    const auto mean = [&](const Matrix<float, 7, 1> &input) {
        const Matrix<float, 16, 1> x1 = (w1 * input + b1).cwiseMax(0.0f);
        const Matrix<float, 16, 1> x2 = (w2 * x1 + b2).cwiseMax(0.0f);
        return w3.dot(x2) + rl_b3[0];
    };

    const float direct = mean(observation);
    const float reflected = mean(observation.cwiseProduct(reflection));
    return tanhf((direct - reflected) * 0.5f);
}
