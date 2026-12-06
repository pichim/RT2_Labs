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

    // State feedback gain and state vector
    Matrix<float, 1, 2> K(-0.2043f, 67.4030f);
    Matrix<float, 2, 1> x(0.0f, 0.0f);

    // Reference feedforward gain
    float V = 1.0788f;

    // Observer and estimated state vector
    observer obsv(m_Ts);
    Matrix<float, N, 1> x_hat(0.0f, 0.0f, 0.0f);

    while (true) {
        ThisThread::flags_wait_any(m_ThreadFlag);
        const float time = 1e-6f * (float)(duration_cast<microseconds>(m_Timer.elapsed_time()).count());
        // --------------------- THE LOOP ---------------------

        float w = myDataLogger.get_set_value(time); // Normalized reference from the GUI

        const float y1 = m_IO_handler->read_ain1(); // capacitor voltage [V]
        x_hat = obsv.do_step(u, y1);
        u = V * (w + exc) - K * x_hat.block<2, 1>(0, 0);
        u = saturate(u, 1.65f - 1.0f, 1.65f + 1.0f);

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
