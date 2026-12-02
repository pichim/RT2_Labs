#pragma once

#define RL_MAX_SPEED 30.0f // joint speed bound and input scale [rad/s]

float rl_actor(float theta1, float theta_2_short, float omega1, float omega2, float previous_action);
