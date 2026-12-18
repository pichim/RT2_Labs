#include "IO_handler.h"
#include "fast_realtime_thread.h"
#include "mbed.h"
#include "realtime_thread.h"

float Ts = 200.0e-6f;      // 5 kHz UART polling; Python sets the control period
float Ts_fast = 100.0e-6f; // 10 kHz current control; PWM remains at 20 kHz

int main()
{
    // Input/Output handling
    IO_handler io_handler;
    BufferedSerial uart_serial(USBTX, USBRX, 230400);
    uart_serial.set_blocking(false); // never wait for a complete packet in the polling thread

    // Fast current control and UART communication share the I/O handler
    fast_realtime_thread fast_rt_thread(io_handler, Ts_fast);
    realtime_thread rt_thread(&io_handler, &uart_serial, Ts);

    fast_rt_thread.start_loop();
    rt_thread.start_loop();

    while (true) {
        ThisThread::sleep_for(500ms);
    }
}
