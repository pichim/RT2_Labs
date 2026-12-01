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
realtime_thread::realtime_thread(IO_handler *io_handler, float Ts, float Ts_fast)
    : m_Thread(osPriorityHigh1, 4096)
    , m_fast_rt_thread(*io_handler, Ts_fast)
{
    m_Ts = Ts;                 // the sampling time
    m_IO_handler = io_handler; // a pointer to the io handler
    m_state = INIT;
    m_IO_handler->set_user_led(false);
    m_Timer.reset();
    m_Timer.start();
}

realtime_thread::~realtime_thread() {}

// this is the main loop called every Ts with high priority
void realtime_thread::loop()
{
    // State feedback with current input, from matlab/inv_rot_pen_ini.m.
    // x = [theta1; shortangle(theta2-pi); omega1; omega2].
    Matrix<float, 1, 4> K(-0.447213595f, 3.437582984f, -0.155543856f, 0.303057827f);
    Matrix<float, 4, 1> x(0.0f, 0.0f, 0.0f, 0.0f);
    const float V = -0.447213595f;
    const float i_max = 0.5f;
    const float phi2_enable = 0.1745329252f;  // rad, 10 deg
    const float phi2_disable = 0.5235987756f; // rad, 30 deg

    // User LED: 2 Hz blink while ARMED, solid while BALANCE, off in INIT.
    uint16_t led_counter = 0;
    const uint16_t led_half_period = static_cast<uint16_t>(0.25f / m_Ts + 0.5f);
    bool led_on = false;

    // GPA excitation placement will be finalized separately.
    // float exc = 0.0f;

    while (true) {
        ThisThread::flags_wait_any(m_ThreadFlag);
        const float time = 1e-6f * (float)(duration_cast<microseconds>(m_Timer.elapsed_time()).count());
        m_IO_handler->set_enable_rtt_do(true);
        // --------------------- THE LOOP ---------------------

        const auto measurements = m_fast_rt_thread.get_measurements();
        if (!measurements.valid) {
            m_IO_handler->set_enable_rtt_do(false);
            continue;
        }

        float w = myDataLogger.get_set_value(time); // get set values from the GUI [rad]

        // Latest filtered measurements from the fast thread.
        const float current = measurements.current;
        const float theta1 = measurements.theta1;
        const float theta2 = measurements.theta2;
        const float omega1 = measurements.omega1;
        const float omega2 = measurements.omega2;
        const float phi2 = shortangle(theta2 - M_PIf);
        x << theta1, phi2, omega1, omega2;

        // State machine: manually bring the pendulum upright; no automatic swing-up/down.
        // Rearming does not reset the encoders or their velocity filters.
        const bool do_transition = m_IO_handler->get_and_reset_button_state();
        switch (m_state) {
            case INIT: {
                // ------------------- INIT -------------------
                // Motor disabled; a fresh button press is required to arm.
                if (do_transition) {
                    m_state = ARMED;
                    led_on = true;
                }
                break;
            }
            case ARMED: {
                // ------------------- ARMED -------------------
                // Keep the motor disabled until the pendulum enters the capture band.
                if (do_transition)
                    m_state = INIT;
                else if (fabsf(phi2) <= phi2_enable)
                    m_state = BALANCE;
                break;
            }
            case BALANCE: {
                // ------------------- BALANCE ----------------
                // Disarm on button press or when leaving the outer angle band.
                if (do_transition || fabsf(phi2) >= phi2_disable)
                    m_state = INIT;
                break;
            }
            default:
                m_state = INIT;
                break;
        }

        float i_des = 0.0f;
        if (m_state == BALANCE) {
            // Control law from Simulink: current input is already accounted for in K/V.
            i_des = V * w - K * x;
            // i_des = V * (w + exc) - K * x; // GPA: finalize excitation placement later.
            i_des = saturate(i_des, -i_max, i_max);
        }

        m_fast_rt_thread.update_state(m_state == BALANCE, i_des);

        if (m_state == ARMED) {
            if (++led_counter >= led_half_period) {
                led_counter = 0;
                led_on = !led_on;
            }
        } else {
            led_counter = 0;
            led_on = m_state == BALANCE;
        }
        m_IO_handler->set_user_led(led_on);

        // Log the current request and measured state.
        myDataLogger.write_to_log(time,
                                  i_des,   // 1: current request before compensation and smoothing [A]
                                  current, // 2: filtered measured current [A]
                                  theta1,  // 3: arm angle [rad]
                                  phi2,    // 4: pendulum angle relative to upright [rad]
                                  omega1,  // 5: arm angular velocity [rad/s]
                                  omega2); // 6: pendulum angular velocity [rad/s]

        // GPA preparation only; select excitation and measured transfer function first.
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
    m_fast_rt_thread.start_loop();
    m_Thread.start(callback(this, &realtime_thread::loop));
    m_Ticker.attach(callback(this, &realtime_thread::send_thread_flag),
                    microseconds{static_cast<int64_t>(m_Ts * 1e6f)});
}
