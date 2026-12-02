#include "realtime_thread.h"

#include <chrono>
#include <cmath>
#include <cstdint>

#include "DataLogger.h"
#include "GPA.h"

extern DataLogger myDataLogger;
extern GPA myGPA;

#ifndef M_PIf
#define M_PIf 3.14159265358979323846f // pi
#endif

using namespace Eigen;
using namespace std::chrono;

// constructor for realtime_thread loop
realtime_thread::realtime_thread(IO_handler *io_handler, float Ts)
    : m_Thread(osPriorityHigh1, 4096)
{
    m_Ts = Ts;                 // the sampling time
    m_IO_handler = io_handler; // a pointer to the io handler
    m_state = INIT;
    m_Timer.reset();
    m_Timer.start();
}

realtime_thread::~realtime_thread() {}

// this is the main loop called every Ts with high priority
void realtime_thread::loop()
{
    // State feedback with current input, from matlab/inv_rot_pen_ini.m
    // x = [theta1; shortangle(theta2-pi); omega1; omega2]
    Matrix<float, 1, 4> K(-0.447213595f, 3.437582984f, -0.155543856f, 0.303057827f);
    Matrix<float, 4, 1> x(0.0f, 0.0f, 0.0f, 0.0f);
    const float V = -0.447213595f;
    const float i_max = 0.5f;
    const float phi2_enable = 10.0f * (M_PIf / 180.0f);  // capture angle [rad]
    const float phi2_disable = 30.0f * (M_PIf / 180.0f); // lockout angle [rad]

    // GPA excitation placement will be finalized separately
    // float exc = 0.0f;

    while (true) {
        ThisThread::flags_wait_any(m_ThreadFlag);
        const float time = 1e-6f * (float)(duration_cast<microseconds>(m_Timer.elapsed_time()).count());
        m_IO_handler->set_enable_rtt_do(true);
        // --------------------- THE LOOP ---------------------

        float w = myDataLogger.get_set_value(time); // get set values from the GUI [rad]

        // Update the filtered snapshot and read the values from the I/O handler
        m_IO_handler->update();
        const float current = m_IO_handler->get_filtered_current();
        const float theta1 = m_IO_handler->get_filtered_theta1();
        const float theta2 = m_IO_handler->get_filtered_theta2();
        const float omega1 = m_IO_handler->get_filtered_omega1();
        const float omega2 = m_IO_handler->get_filtered_omega2();
        const float theta_2_short = shortangle(theta2 - M_PIf);
        x << theta1, theta_2_short, omega1, omega2;

        // State machine: manually bring the pendulum upright; no automatic swing-up/down
        // Rearming does not reset the encoders or their velocity filters
        const bool do_transition = m_IO_handler->get_and_reset_button_state();
        if (m_IO_handler->is_motor_stop_latched() && m_state != LOCKED_OUT) {
            m_state = LOCKED_OUT;
            m_IO_handler->set_user_led_off();
        }
        switch (m_state) {
            case INIT: {
                // ------------------- INIT -------------------
                // Motor disabled; a fresh button press is required to arm
                if (do_transition) {
                    m_state = ARMED;
                    m_IO_handler->set_user_led_blinking();
                }
                break;
            }
            case ARMED: {
                // ------------------- ARMED -------------------
                // Keep the motor disabled until the pendulum enters the capture band
                if (do_transition) {
                    m_state = INIT;
                    m_IO_handler->set_user_led_off();
                } else if (fabsf(theta_2_short) <= phi2_enable) {
                    m_state = BALANCE;
                    m_IO_handler->set_user_led_on();
                }
                break;
            }
            case BALANCE: {
                // ------------------- BALANCE ----------------
                // Require a reset after an outer angle trip, even if B1 is also pressed
                if (fabsf(theta_2_short) >= phi2_disable) {
                    m_state = LOCKED_OUT;
                    m_IO_handler->set_user_led_off();
                } else if (do_transition) {
                    m_state = INIT;
                    m_IO_handler->set_user_led_off();
                }
                break;
            }
            case LOCKED_OUT: {
                // Keep the motor disabled until the microcontroller restarts
                break;
            }
            default:
                m_state = INIT;
                m_IO_handler->set_user_led_off();
                break;
        }

        // Enable the h-bridge and apply the state feedback control law only in BALANCE mode
        bool enable_motor = false;
        float i_des = 0.0f;
        if (m_state == BALANCE) {
            enable_motor = true;
            // Control law from Simulink: current input is already accounted for in K/V
            i_des = V * w - K * x;
            // i_des = V * (w + exc) - K * x; // GPA: finalize excitation placement later
            i_des = saturate(i_des, -i_max, i_max);
        }
        m_IO_handler->set_motor_command(enable_motor, i_des);

        // Log the current request and measured state
        myDataLogger.write_to_log(time,
                                  i_des,         // 1: current request before compensation and smoothing [A]
                                  current,       // 2: filtered measured current [A]
                                  theta1,        // 3: arm angle [rad]
                                  theta_2_short, // 4: pendulum angle relative to upright [rad]
                                  omega1,        // 5: arm angular velocity [rad/s]
                                  omega2);       // 6: pendulum angular velocity [rad/s]

        // GPA preparation only; select excitation and measured transfer function first
        // exc = myGPA.update(i_des, theta1);
        m_IO_handler->set_enable_rtt_do(false);
    }
}

float realtime_thread::saturate(float x, float ll, float ul)
{
    if (x > ul)
        return ul;
    else if (x < ll)
        return ll;
    return x;
}

float realtime_thread::shortangle(float angle) { return atan2f(sinf(angle), cosf(angle)); }

void realtime_thread::send_thread_flag() { m_Thread.flags_set(m_ThreadFlag); }

void realtime_thread::start_loop()
{
    m_Thread.start(callback(this, &realtime_thread::loop));
    m_Ticker.attach(callback(this, &realtime_thread::send_thread_flag),
                    microseconds{static_cast<int64_t>(m_Ts * 1e6f)});
}
