#include "fast_realtime_thread.h"

#include <chrono>
#include <cmath>
#include <cstdint>

#include "platform/CriticalSectionLock.h"

// Uncomment to enable the existing 3 kHz current-controller roll-off.
// #define ENABLE_CURRENT_ROLLOFF

using namespace std::chrono;

constexpr float SUPPLY_VOLTAGE = 24.0f;
constexpr float OFFSET_VOLTAGE = 2.0f; // motor deadzone compensation
constexpr float CURRENT_LIMIT = 1.0f;  // maximum current reference magnitude [A]
constexpr float I_FRICTION = 0.0205f;  // current friction compensation [A]

fast_realtime_thread::fast_realtime_thread(IO_handler &io_handler, float Ts)
    : m_Thread(osPriorityHigh2, 4096)
    , m_Ts(Ts)
    , m_IO_handler(io_handler)
{
    // Encoder notches and current setpoint smoothing, as in the original fast loop.
    m_notch_encoders[0].notchInit(680.0f, 0.6f, m_Ts);
    m_notch_encoders[1].notchInit(680.0f, 0.6f, m_Ts);
    m_low_pass2_current_setpoint.lowPass2Init(500.0f, 0.9f, m_Ts);

    // Current controller, matching matlab/inv_rot_pen_ini.m.
    const float kp_i = 2.5f;
    const float tn_i = 0.0013f / 4.5320f; // existing integral time constant (L / R)
    const float ki_i = kp_i / tn_i;
#ifdef ENABLE_CURRENT_ROLLOFF
    const float tau_ro_i = 1.0f / (2.0f * M_PIf * 3.0e3f);
#else
    const float tau_ro_i = 0.0f;
#endif
    m_pid_cntrl.setup(
        kp_i, ki_i, 0.0f, 0.0f, tau_ro_i, m_Ts, -SUPPLY_VOLTAGE + OFFSET_VOLTAGE, SUPPLY_VOLTAGE - OFFSET_VOLTAGE);

    // Differentiate at the fast rate and low-pass filter for the 500 Hz loop.
    const float Tf = 1.0f / (2.0f * M_PIf * 100.0f);
    const float f_down = 125.0f;
    const float d_down = 0.70710678f;
    for (int i = 0; i < 2; ++i) {
        m_fil_diff[i].differentiatingLowPass1Init(Tf, m_Ts);
        m_fil_theta[i].lowPass2Init(f_down, d_down, m_Ts);
        m_fil_omega[i].lowPass2Init(f_down, d_down, m_Ts);
    }
    m_fil_current.lowPass2Init(f_down, d_down, m_Ts);
}

void fast_realtime_thread::update_state(bool enable, float current_request)
{
    CriticalSectionLock lock;
    m_command = {enable, current_request};
}

fast_realtime_thread::Measurements fast_realtime_thread::get_measurements()
{
    CriticalSectionLock lock;
    return m_measurements;
}

void fast_realtime_thread::loop()
{
    bool first_measurement = true;
    while (true) {
        ThisThread::flags_wait_any(m_ThreadFlag);
        m_IO_handler.set_enable_frtt_do(true);

        // Read current and both encoders once.
        m_IO_handler.update();
        const float current = m_IO_handler.get_current();
        const float theta_raw[2] = {m_IO_handler.get_theta1(), m_IO_handler.get_theta2()};
        if (first_measurement) {
            // Initialize angle histories at the measured angle and velocity at zero.
            for (int i = 0; i < 2; ++i) {
                m_notch_encoders[i].reset(theta_raw[i], theta_raw[i]);
                m_fil_diff[i].reset(theta_raw[i], 0.0f);
                m_fil_theta[i].reset(theta_raw[i], theta_raw[i]);
                m_fil_omega[i].reset(0.0f, 0.0f);
            }
            m_fil_current.reset(current, current);
            first_measurement = false;
        }

        const float theta1 = m_notch_encoders[0](theta_raw[0]);
        const float theta2 = m_notch_encoders[1](theta_raw[1]);
        const float omega1 = m_fil_diff[0](theta1);
        const float omega2 = m_fil_diff[1](theta2);
        // The slower loop reads these low-pass filtered measurements.
        const Measurements measurements{m_fil_current(current),
                                        m_fil_theta[0](theta1),
                                        m_fil_theta[1](theta2),
                                        m_fil_omega[0](omega1),
                                        m_fil_omega[1](omega2),
                                        true};

        Command command;
        {
            CriticalSectionLock lock;
            command = m_command;
            m_measurements = measurements;
        }

        // Only the fast loop writes motor enable, direction and PWM.
        if (command.enable && std::isfinite(command.current_request) && std::isfinite(current)) {
            // Apply friction compensation after the student controller's saturation.
            float current_setpoint = command.current_request;
            if (current_setpoint > 0.0f)
                current_setpoint += I_FRICTION;
            else if (current_setpoint < 0.0f)
                current_setpoint -= I_FRICTION;

            current_setpoint = fminf(fmaxf(current_setpoint, -CURRENT_LIMIT), CURRENT_LIMIT);
            const float filtered_setpoint = m_low_pass2_current_setpoint(current_setpoint);
            const float current_reference = fminf(fmaxf(filtered_setpoint, -CURRENT_LIMIT), CURRENT_LIMIT);
            const float current_error = current_reference - current;
            const float u = m_pid_cntrl.update(current_error, current);

            // Calculate direction and PWM, including the motor deadzone offset.
            m_IO_handler.set_dir(u > 0.0f ? 0 : 1);
            const float pwm = fminf((fabsf(u) + OFFSET_VOLTAGE) / SUPPLY_VOLTAGE, 1.0f);
            m_IO_handler.write_pwm_motor(pwm);
            m_IO_handler.set_enable_motor(true);
        } else {
            m_IO_handler.set_enable_motor(false);
            m_IO_handler.write_pwm_motor(0.0f);
            m_pid_cntrl.reset();
            m_low_pass2_current_setpoint.reset(0.0f, 0.0f);
        }

        m_IO_handler.set_enable_frtt_do(false);
    }
}

void fast_realtime_thread::send_thread_flag() { m_Thread.flags_set(m_ThreadFlag); }

void fast_realtime_thread::start_loop()
{
    m_Thread.start(callback(this, &fast_realtime_thread::loop));
    m_Ticker.attach(callback(this, &fast_realtime_thread::send_thread_flag),
                    microseconds{static_cast<int64_t>(m_Ts * 1e6f)});
}
