#pragma once

#include <Eigen/Dense>

#include "IO_handler.h"
#include "ThreadFlag.h"
#include "fast_realtime_thread.h"
#include "mbed.h"

class realtime_thread
{
public:
    realtime_thread(IO_handler *, float Ts, float Ts_fast);
    virtual ~realtime_thread();
    void start_loop();

private:
    enum ControlState {
        INIT,
        ARMED,
        BALANCE
    };

    IO_handler *m_IO_handler;
    void loop();
    Thread m_Thread;
    Ticker m_Ticker;
    ThreadFlag m_ThreadFlag;
    Timer m_Timer;
    float m_Ts;
    ControlState m_state;
    fast_realtime_thread m_fast_rt_thread;
    void send_thread_flag();
    float saturate(float, float, float);
    float shortangle(float);
};
