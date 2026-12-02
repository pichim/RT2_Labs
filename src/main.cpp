#include "DataLogger.h"
#include "GPA.h"
#include "IO_handler.h"
#include "fast_realtime_thread.h"
#include "mbed.h"
#include "realtime_thread.h"
#include "uart_comm_thread_receive.h"
#include "uart_comm_thread_send.h"

// IMPORTANT:
// - Do NOT set the BufferedSerial to non-blocking mode, as this will break proper communication!

float Ts = 2.0e-3f;                          // 500 Hz state feedback
float Ts_fast = 100.0e-6f;                   // 10 kHz current control; PWM remains at 20 kHz
GPA myGPA(1.0f, 245.0f, 30, 0.1f, 0.2f, Ts); // prepared for realtime_thread; update/excitation are commented out
DataLogger myDataLogger(1);

int main()
{
    // Input/Output handling
    IO_handler io_handler;

    // Communication: MATLAB app only; no Simulink current-command exchange
    BufferedSerial uart_serial(USBTX, USBRX, 115200);                     // leave this blocking!
    uart_comm_thread_send uart_com_send(&io_handler, &uart_serial, .01f); // send communication thread
    uart_comm_thread_receive uart_com_receive(&uart_serial, .01f);        // receive communication thread

    // Fast current control and student state feedback share the I/O handler
    fast_realtime_thread fast_rt_thread(io_handler, Ts_fast);
    realtime_thread rt_thread(&io_handler, Ts);

    // Start the communication and control threads
    uart_com_receive.start_uart();
    uart_com_send.start_uart();
    fast_rt_thread.start_loop();
    rt_thread.start_loop();

    while (true) {
        ThisThread::sleep_for(500ms);
    }
}
