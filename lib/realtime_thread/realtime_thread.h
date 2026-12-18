#pragma once

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>

#include "IO_handler.h"
#include "ThreadFlag.h"
#include "mbed.h"

class realtime_thread
{
public:
    realtime_thread(IO_handler *, BufferedSerial *, float Ts);
    virtual ~realtime_thread();
    void start_loop();

private:
    // Command modes shared with python/controller.py
    enum ControlState {
        INIT,
        ARMED,
        BALANCE,
        LOCKED_OUT
    };

    IO_handler *m_IO_handler;
    BufferedSerial *m_uart_serial;
    void loop();
    Thread m_Thread;
    Ticker m_Ticker;
    ThreadFlag m_ThreadFlag;
    float m_Ts;
    void send_thread_flag();
};
