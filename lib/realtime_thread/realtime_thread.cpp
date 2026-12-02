#include "realtime_thread.h"

#include <chrono>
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
    m_IO_handler->disable_escon();
    m_Timer.reset();
    m_Timer.start();
}

realtime_thread::~realtime_thread() {}

// this is the main loop called every Ts with high priority
void realtime_thread::loop()
{
    // Motor torque constant [Nm/A]
    const float km = 36.9e-3f;

    // // --- AUFGABE 5.2 ---
    // // State feedback gains and state vector for cube angle and angular velocity
    // Matrix<float, 1, 2> K2(-1.0557f, -0.0675f);
    // Matrix<float, 2, 1> x2(0.0f, 0.0f);

    // --- AUFGABE 6.5 ---
    // State feedback with integral action on the flywheel speed error
    Matrix<float, 1, 4> K4(-2.1929f, -0.2016f, -0.0042f, 0.0100f);
    Matrix<float, 4, 1> x4(0.0f, 0.0f, 0.0f, 0.0f);
    float xi = 0.0f;

    // --- AUFGABE 7.1 ---
    // Proportional gain for flywheel speed control
    const float kp = 0.2f;

    // --- AUFGABE 7.5 ---
    // Excitation for the frequency response measurement
    float exc = 0.0f;

    while (true) {
        ThisThread::flags_wait_any(m_ThreadFlag);
        const float time = 1e-6f * (float)(duration_cast<microseconds>(m_Timer.elapsed_time()).count());
        // --------------------- THE LOOP ---------------------

        float w = myDataLogger.get_set_value(time); // Flywheel speed reference from the GUI [rad/s]

        // Update the sensor readings and read them from the I/O handler
        m_IO_handler->update();
        const float phi_fw_vel = m_IO_handler->get_phi_fw_vel(); // Flywheel angular velocity [rad/s]
        const float gz = m_IO_handler->get_gz();               // Cube angular velocity about Z [rad/s]
        const float phi_bd = m_IO_handler->get_phi_bd();        // Estimated cube angle [rad]

        // // --- AUFGABE 3.2 ---
        // Log the cube angle estimate from the complementary filter
        // myDataLogger.write_to_log(time, phi_bd, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);

        // Use the button to enable the drive and switch between speed control and balance
        float i_des = 0.0f;
        const bool do_transition = m_IO_handler->get_and_reset_button_state();
        switch (m_state) {
            case INIT: {
                // ------------------- INIT -------------------
                // Keep the drive disabled until the first button press
                m_IO_handler->disable_escon();

                // Enter FLAT on a button press
                if (do_transition) {
                    m_state = FLAT;
                    m_IO_handler->enable_escon();
                }
                break;
            }
            case FLAT: {
                // ------------------- FLAT -------------------

                // --- AUFGABE 7.1 ---
                // Use proportional control for flywheel speed
                i_des = kp * (w - phi_fw_vel);

                // // --- AUFGABE 7.5 ---
                // // Add excitation to measure the speed-loop frequency response
                // i_des = kp * (w - phi_fw_vel + (exc + 4.0f * M_PIf));

                // Enter BALANCE on a button press
                if (do_transition) {
                    m_state = BALANCE;
                }
                break;
            }
            case BALANCE: {
                // ------------------- BALANCE ----------------

                // // --- AUFGABE 5.2 ---
                // // Stabilize the cube using its angle and angular velocity
                // x2 << phi_bd, gz;
                // const float M = -K2 * x2;
                // i_des = M / km;

                // --- AUFGABE 6.5 ---
                // Integrate the flywheel speed error and apply state feedback
                const float err = w - phi_fw_vel;
                xi = saturate(xi + m_Ts * err, -5.0f * km / K4(3), 5.0f * km / K4(3));
                x4 << phi_bd, gz, phi_fw_vel, xi;
                const float M = -K4 * x4;
                i_des = M / km;

                // Enter FLAT on a button press
                if (do_transition) {
                    m_state = FLAT;
                    // --- AUFGABE 7.2 ---
                    // Reset the integrator when leaving BALANCE
                    xi = 0.0f;
                }
                break;
            }
            default:
                break;
        }

        // Send the current request to the ESCON drive
        // --- AUFGABE 5.2 ---
        // Limit the current request to ±15 A
        i_des = saturate(i_des, -CURRENT_LIMIT, CURRENT_LIMIT);

        m_IO_handler->write_current(i_des);

        // --- AUFGABE 7.4 ---
        // Log the speed reference, current request and balance-controller state
        // Channels 3-6 update only in BALANCE and retain their last values in INIT and FLAT
        // They start at zero until the first BALANCE sample
        myDataLogger.write_to_log(time,
                                  w,      // 1: flywheel speed reference [rad/s]
                                  i_des,  // 2: motor current request [A]
                                  x4(0),  // 3: cube angle [rad]
                                  x4(1),  // 4: cube angular velocity [rad/s]
                                  x4(2),  // 5: flywheel angular velocity [rad/s]
                                  x4(3)); // 6: integrated flywheel speed error [rad]

        // --- AUFGABE 7.5 ---
        // Update the frequency response measurement and compute the next excitation sample
        exc = myGPA.update(i_des, phi_fw_vel);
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

void realtime_thread::send_thread_flag() { m_Thread.flags_set(m_ThreadFlag); }

void realtime_thread::start_loop()
{
    m_Thread.start(callback(this, &realtime_thread::loop));
    m_Ticker.attach(callback(this, &realtime_thread::send_thread_flag),
                    microseconds{static_cast<int64_t>(m_Ts * 1e6f)});
}
