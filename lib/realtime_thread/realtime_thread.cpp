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

    // --- P1, AUFGABE 1.8 ---
    // Excitation for the frequency response measurement
    float exc(0.0f);

    // --- P2, AUFGABE 1.4 ---
    // State feedback gain and state vector
    Matrix<float, 1, 2> K(1.4180f, 7.3414f);
    Matrix<float, 2, 1> x(0.0f, 0.0f);

    // --- P2, AUFGABE 1.5 ---
    // Reference feedforward gain
    const float V = 9.7594f;

    // --- P2, AUFGABE 2.5 ---
    // Observer and estimated state vector
    observer obsv(m_Ts);
    Matrix<float, 2, 1> x_hat(0.0f, 0.0f);

    while (true) {
        ThisThread::flags_wait_any(m_ThreadFlag);
        const float time = 1e-6f * (float)(duration_cast<microseconds>(m_Timer.elapsed_time()).count());
        // --------------------- THE LOOP ---------------------

        float w = myDataLogger.get_set_value(time); // Normalized reference from the GUI

        const float y1 = m_IO_handler->read_ain1(); // normalized analog input 1
        const float y2 = m_IO_handler->read_ain2(); // normalized analog input 2

        // m_IO_handler->write_aout(w); // write to analog output

        // // --- P1, AUFGABE 1.11 ---
        // // Log the reference and both measured inputs
        // myDataLogger.write_to_log(time, w, y1, y2, 0.0f, 0.0f, 0.0f);

        // // --- P1, AUFGABE 1.12 ---
        // // Apply proportional control with gain 4
        // u = 4.0f * (w - y2);          // simple P controller, gain = 4.0f
        // u = saturate(u, -1.0f, 1.0f); // clamp the output to ±1
        // m_IO_handler->write_aout(u);  // write to analog output
        // myDataLogger.write_to_log(time, w, y1, y2, u, 0.0f, 0.0f);

        // // --- P2, AUFGABE 1.4 ---
        // // Apply state feedback using the two measured states and gain K
        // x << y1, y2;                  // state vector
        // u = w - K * x;                // state feedback control law
        // u = saturate(u, -1.0f, 1.0f); // clamp the output to ±1
        // m_IO_handler->write_aout(u);  // write to analog output
        // myDataLogger.write_to_log(time, w, y1, y2, u, 0.0f, 0.0f);

        // // --- P2, AUFGABE 1.5 ---
        // // Apply measured-state feedback with reference feedforward gain V
        // x << y1, y2;                  // state vector
        // u = V * w - K * x;            // state feedback control law
        // u = saturate(u, -1.0f, 1.0f); // clamp the output to ±1
        // m_IO_handler->write_aout(u);  // write to analog output
        // myDataLogger.write_to_log(time, w, y1, y2, u, 0.0f, 0.0f);

        // --- P2, AUFGABE 2.5 & 2.6 ---
        // Estimate the state from the previous output and the second measurement
        x_hat = obsv.do_step(u, y2);
        // x << y1, y2;                   // state vector
        // u = V * w - K * x;             // state feedback control law
        u = V * (w + exc) - K * x_hat; // apply feedback using the estimated state x_hat
        u = saturate(u, -1.0f, 1.0f);  // clamp the output to ±1
        m_IO_handler->write_aout(u);   // write to analog output
        // Log the reference, measured inputs, control output and observer states
        myDataLogger.write_to_log(time,
                                  w,         // 1: reference [normalized]
                                  y1,        // 2: analog input 1 [normalized]
                                  y2,        // 3: analog input 2 [normalized]
                                  u,         // 4: analog output command [normalized]
                                  x_hat(0),  // 5: estimated first state [normalized]
                                  x_hat(1)); // 6: estimated second state [normalized]

        // --- P1, AUFGABE 1.8 ---
        // Keep exc as the GPA excitation signal
        // m_IO_handler->write_aout(exc); // write to analog output
        // Use exc for excitation-to-output or u for plant-input-to-output
        exc = myGPA.update(exc, y2); // Compute the next excitation sample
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
