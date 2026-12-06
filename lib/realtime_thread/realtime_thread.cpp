#include "realtime_thread.h"

#include <chrono>
#include <cstdint>

#include "DataLogger.h"
#include "GPA.h"

extern DataLogger myDataLogger;
extern GPA myGPA;

using namespace Eigen;
using namespace std::chrono;

// constructor for realtime_thread loop
realtime_thread::realtime_thread(IO_handler *io_handler, float Ts)
    : m_Thread(osPriorityHigh1, 4096)
{
    m_Ts = Ts;                 // the sampling time
    m_IO_handler = io_handler; // a pointer to the io handler
    m_Timer.reset();
    m_Timer.start();
}

realtime_thread::~realtime_thread() {}

// this is the main loop called every Ts with high priority
void realtime_thread::loop()
{
    // Keep the previous control output for the observer update
    float u(0.0f);

    // Excitation for the frequency response measurement
    float exc(0.0f);

    // State feedback with integral action on the capacitor voltage error
    Matrix<float, 1, 3> K(1.8011f, 117.6506f, -1642.6217f);
    Matrix<float, 3, 1> x(0.0f, 0.0f, 0.0f);
    float xi = 0.0f;
    const float integral_gain = -K(2);
    const float u_min = 1.65f - 1.0f;
    const float u_max = 1.65f + 1.0f;

    // Observer and estimated state vector
    observer obsv(m_Ts);
    Matrix<float, N, 1> x_hat(0.0f, 0.0f, 0.0f);

    while (true) {
        ThisThread::flags_wait_any(m_ThreadFlag);
        const float time = 1e-6f * (float)(duration_cast<microseconds>(m_Timer.elapsed_time()).count());
        // --------------------- THE LOOP ---------------------

        float w = myDataLogger.get_set_value(time); // capacitor voltage reference [V]

        const float y1 = m_IO_handler->read_ain1(); // capacitor voltage [V]
        x_hat = obsv.do_step(u, y1);

        const float err = w + exc - y1;
        const float u_feedback = -K(0) * x_hat(0) - K(1) * x_hat(1);
        // Clamp the integral to the DAC range left by the state feedback
        xi = saturate(xi + m_Ts * err,
                      (u_min - u_feedback) / integral_gain,
                      (u_max - u_feedback) / integral_gain);
        x << x_hat(0), x_hat(1), xi;
        u = -K * x;
        u = saturate(u, u_min, u_max);

        m_IO_handler->write_aout(u);   // write to analog output

        // Log the reference, measured inputs, control output and observer states
        myDataLogger.write_to_log(time,
                                  w,         // 1: reference [V]
                                  y1,        // 2: measured capacitor voltage [V]
                                  u,         // 3: DAC command [V]
                                  x_hat(0),  // 4: estimated capacitor voltage [V]
                                  x_hat(1),  // 5: estimated inductor current [A]
                                  x_hat(2)); // 6: estimated input disturbance [V]
        exc = myGPA.update(u, y1); // Compute the next excitation sample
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
