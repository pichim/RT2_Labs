#pragma once

#include "IIR_Filter.h"
#include "IO_handler.h"
#include "PID_Cntrl.h"
#include "ThreadFlag.h"
#include "mbed.h"

class fast_realtime_thread
{
public:
    struct Measurements {
        float current; // filtered measured current [A]
        float theta1;  // continuous arm angle [rad]
        float theta2;  // continuous pendulum angle [rad]
        float omega1;  // arm velocity [rad/s]
        float omega2;  // pendulum velocity [rad/s]
        bool valid;    // set after the first fast sample
    };

    fast_realtime_thread(IO_handler &io_handler, float Ts);
    void start_loop();
    // Update the command and read the latest complete measurements independently.
    void update_state(bool enable, float current_request);
    Measurements get_measurements();

private:
    struct Command {
        bool enable;
        float current_request;
    };

    void loop();
    void send_thread_flag();

    Thread m_Thread;
    Ticker m_Ticker;
    ThreadFlag m_ThreadFlag;
    float m_Ts;
    IO_handler &m_IO_handler;
    IIR_Filter m_notch_encoders[2];
    IIR_Filter m_low_pass2_current_setpoint;
    PID_Cntrl m_pid_cntrl;

    IIR_Filter m_fil_diff[2];
    IIR_Filter m_fil_theta[2];
    IIR_Filter m_fil_omega[2];
    IIR_Filter m_fil_current;

    Measurements m_measurements{};
    Command m_command{false, 0.0f};
};
