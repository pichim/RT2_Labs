#pragma once

#include "IIR_Filter.h"
#include "IO_handler.h"
#include "PID_Cntrl.h"
#include "ThreadFlag.h"
#include "mbed.h"

class fast_realtime_thread
{
public:
    fast_realtime_thread(IO_handler &io_handler, float Ts);
    void start_loop();

private:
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
};
