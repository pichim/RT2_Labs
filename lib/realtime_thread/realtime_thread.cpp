#include "realtime_thread.h"

#include <chrono>
#include <cmath>
#include <cstdint>

#include "DataLogger.h"
#include "GPA.h"
#include "rl_actor.h"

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
    const float i_max = 1.0f;
    const float theta1_start_offset = 20.0f * M_PIf / 180.0f; // virtual arm angle on the first actor sample [rad]
    float previous_action = 0.0f;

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

        // State machine: arm and start the actor with B1
        // Rearming does not reset the encoders or their velocity filters
        const bool do_transition = m_IO_handler->get_and_reset_button_state();
        const bool run_requested = m_state == RUNNING || (m_state == ARMED && do_transition);
        const bool speed_trip = run_requested && (fabsf(omega1) > RL_MAX_SPEED || fabsf(omega2) > RL_MAX_SPEED);
        if ((m_IO_handler->is_motor_stop_latched() || speed_trip) && m_state != LOCKED_OUT) {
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
                // Start the actor on the second B1 press
                if (do_transition) {
                    previous_action = 0.0f;
                    m_state = RUNNING;
                }
                break;
            }
            case RUNNING: {
                // ------------------- RUNNING ----------------
                if (do_transition) {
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

        // Apply the actor's current request in RUNNING mode
        bool enable_motor = false;
        float i_des = 0.0f;
        if (m_state == RUNNING) {
            enable_motor = true;
            const float theta1_actor = theta1 + (do_transition ? theta1_start_offset : 0.0f);
            previous_action = rl_actor(theta1_actor - w, theta_2_short, omega1, omega2, previous_action);
            i_des = saturate(i_max * previous_action, -i_max, i_max);
        }
        m_IO_handler->set_motor_command(enable_motor, i_des);
        if (enable_motor && do_transition)
            m_IO_handler->set_user_led_on();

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
