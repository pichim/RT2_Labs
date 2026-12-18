#include "realtime_thread.h"

using namespace std::chrono;

// constructor for realtime_thread loop
realtime_thread::realtime_thread(IO_handler *io_handler, BufferedSerial *uart_serial, float Ts)
    : m_IO_handler(io_handler)
    , m_uart_serial(uart_serial)
    , m_Thread(osPriorityHigh1, 4096)
    , m_Ts(Ts)
{
}

realtime_thread::~realtime_thread() {}

// CRC-16/CCITT-FALSE, matching Python binascii.crc_hqx(data, 0xffff)
static uint16_t crc16(const uint8_t *data, unsigned length)
{
    uint16_t crc = 0xffff;
    for (unsigned i = 0; i < length; ++i) {
        crc ^= data[i] << 8;
        for (int bit = 0; bit < 8; ++bit)
            crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1;
    }
    return crc;
}

// Poll UART every Ts. Python sets the control period.
void realtime_thread::loop()
{
    static_assert(sizeof(float) == 4, "UART requires 32-bit floats");
    const float i_max = 0.5f; // current request limit [A], matching python/controller.py
    const float pi = 3.14159265358979323846f;
    const float phi2_disable = 30.0f * (pi / 180.0f); // match PHI2_DISABLE in controller.py

    uint8_t rx[8];  // marker + mode, sequence, current [A], CRC
    uint8_t tx[24]; // marker + status, sequence, five measurements, CRC
    unsigned used = 0;
    uint8_t expected = 0;
    bool connected = false;  // received the initial disabled command
    bool authorized = false; // B1 grants permission for the host to arm
    bool armed = false;      // ARMED or BALANCE, so a timeout must latch the stop

    while (true) {
        ThisThread::flags_wait_any(m_ThreadFlag);
        if (connected && m_IO_handler->command_timed_out()) {
            if (armed)
                m_IO_handler->latch_motor_stop();
            connected = authorized = armed = false;
            used = 0;
        }

        // A request can span several ticks. Only a complete frame can refresh the timer.
        const int n = m_uart_serial->read(rx + used, sizeof(rx) - used);
        if (n <= 0)
            continue;
        used += n;
        if (used < sizeof(rx))
            continue;

        // After a framing error keep the next possible header and its following bytes.
        if ((rx[0] & 0xfc) != 0xa0 || crc16(rx, 6) != (rx[6] | (rx[7] << 8))) {
            if (armed)
                m_IO_handler->latch_motor_stop();
            unsigned start = 1;
            while (start < sizeof(rx) && (rx[start] & 0xfc) != 0xa0)
                ++start;
            used = sizeof(rx) - start;
            memmove(rx, rx + start, used);
            continue;
        }
        used = 0;
        m_IO_handler->set_enable_rtt_do(true);

        const uint8_t sequence = rx[1];
        const uint8_t mode = rx[0] & 3;
        float i_des;
        memcpy(&i_des, rx + 2, sizeof(i_des));
        const bool fresh = connected && sequence == expected && !m_IO_handler->command_timed_out();
        // Consume stale B1 events even on the first request after a disconnect.
        const bool button = m_IO_handler->get_and_reset_button_state() && fresh;

        // Require INIT with B1, then ARMED, before accepting BALANCE.
        if (mode == INIT) {
            authorized = button;
        } else if (!fresh || !authorized || mode == LOCKED_OUT || (mode == BALANCE && !armed)) {
            m_IO_handler->latch_motor_stop();
        } else if (button) {
            authorized = false;
        }
        if (!std::isfinite(i_des) || fabsf(i_des) > i_max || (mode != BALANCE && i_des != 0.0f))
            m_IO_handler->latch_motor_stop();

        m_IO_handler->update();
        // Keep the measurement order in sync with python/main.py.
        const float values[] = {m_IO_handler->get_filtered_theta1(),
                                m_IO_handler->get_filtered_theta2(),
                                m_IO_handler->get_filtered_current(),
                                m_IO_handler->get_filtered_omega1(),
                                m_IO_handler->get_filtered_omega2()};
        for (float value : values)
            if (!std::isfinite(value))
                m_IO_handler->latch_motor_stop();

        // Check the latest upright error as Python used the preceding sample.
        if (mode == BALANCE && std::isfinite(values[1]) && fabsf(remainderf(values[1] - pi, 2.0f * pi)) >= phi2_disable)
            m_IO_handler->latch_motor_stop();

        armed = authorized && (mode == ARMED || mode == BALANCE) && !m_IO_handler->is_motor_stop_latched();
        const bool enable = armed && mode == BALANCE;
        m_IO_handler->set_motor_command(enable, enable ? i_des : 0.0f);
        if (enable)
            m_IO_handler->set_user_led_on();
        else if (armed)
            m_IO_handler->set_user_led_blinking();
        else
            m_IO_handler->set_user_led_off();

        // Echo the sequence and report the button event and stop latch.
        tx[0] = 0x50 | (button ? 1 : 0) | (m_IO_handler->is_motor_stop_latched() ? 2 : 0);
        tx[1] = sequence;
        memcpy(tx + 2, values, sizeof(values));
        const uint16_t crc = crc16(tx, 22);
        memcpy(tx + 22, &crc, sizeof(crc));
        expected = sequence + 1;
        connected = true;
        if (m_uart_serial->write(tx, sizeof(tx)) != static_cast<int>(sizeof(tx)))
            m_IO_handler->latch_motor_stop();

        m_IO_handler->set_enable_rtt_do(false);
    }
}

void realtime_thread::send_thread_flag()
{
    m_IO_handler->check_motor_timeout();
    m_Thread.flags_set(m_ThreadFlag);
}

void realtime_thread::start_loop()
{
    m_Thread.start(callback(this, &realtime_thread::loop));
    m_Ticker.attach(callback(this, &realtime_thread::send_thread_flag),
                    microseconds{static_cast<int64_t>(m_Ts * 1e6f)});
}
