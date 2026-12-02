#include "DataLogger.h"
#include "GPA.h"
#include "IO_handler.h"
#include "mbed.h"
#include "realtime_thread.h"
#include "uart_comm_thread_receive.h"
#include "uart_comm_thread_send.h"

// IMPORTANT:
// - Do NOT set the BufferedSerial to non-blocking mode, as this will break proper communication!
// At Ts = 200 µs under PlatformIO, the trapezoidal observer update was unstable
// The forward Euler update in observer.cpp resolved it

// float Ts = 1.0f / 500.0f;
// float Ts = 1.0f / 5.0e3f;
float Ts = 1.0f / 10.0e3f;                    // 10 kHz because GPA and UART did not work at 20 kHz
GPA myGPA(1.0f, 1000.0f, 30, 0.1f, 0.2f, Ts); // MATLAB can set the GPA parameters over UART
DataLogger myDataLogger(1);

int main()
{
    // Initialize the I/O handler
    IO_handler io_handler;

    // Set up UART communication with MATLAB
    BufferedSerial uart_serial(USBTX, USBRX, 115200);                     // leave this blocking!
    uart_comm_thread_send uart_com_send(&io_handler, &uart_serial, .01f); // UART send thread
    uart_comm_thread_receive uart_com_receive(&uart_serial, .01f);        // UART receive thread

    // Create the real-time controller
    realtime_thread rt_thread(&io_handler, Ts);

    // Start the communication and control threads
    uart_com_receive.start_uart();
    uart_com_send.start_uart();
    rt_thread.start_loop();

    while (true) {
        ThisThread::sleep_for(500ms);
    }
}
