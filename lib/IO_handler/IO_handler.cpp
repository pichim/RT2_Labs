#include "IO_handler.h"

#include "platform/CriticalSectionLock.h"

#define ENCODER_MOTOR_COUNTS_PER_TURN (4 * 4096)    // 4096 PPR encoder with x4 decoding
#define ENCODER_PENDULUM_COUNTS_PER_TURN (4 * 1024) // 1024 PPR encoder with x4 decoding
#define MOTOR_PWM_PERIOD_US 50                      // 20 kHz PWM
#define MOTOR_STOP_PIN PA_8                         // Arduino D7 on CN9

// constructors
IO_handler::IO_handler()
    : m_button(BUTTON1)
    , m_motor_stop_button(MOTOR_STOP_PIN, PullUp)
    , m_user_led(LED1, 0)
    , m_encoder_motor(PA_6, PC_7, ENCODER_MOTOR_COUNTS_PER_TURN)
    , m_encoder_pendulum(PB_6, PB_7, ENCODER_PENDULUM_COUNTS_PER_TURN)
    , m_enable(PB_9, 0)
    , m_pwm(PB_15)
    , m_pwm_val(0.0f)
    , m_dir(PB_14, 0)
    , m_current_sensor(PA_7)
    , m_fault(PB_8)
    , m_rtt_do(PB_4, 0)
    , m_frtt_do(PB_5, 0)
{
    m_command_timer.start();
    m_sample_timer.start();

    // B1 is active low on NUCLEO-F446RE; use the existing 20 ms debounce
    m_button.fall(callback(this, &IO_handler::button_pressed));

    m_pwm.period_us(MOTOR_PWM_PERIOD_US);
    m_pwm.write(0.0f); // ensure PWM is zero after configuring the period

    // The normally closed stop switch holds D7 low until pressed or unplugged
    m_motor_stop_button.rise(callback(this, &IO_handler::latch_motor_stop));
    if (m_motor_stop_button.read() != 0)
        latch_motor_stop();
}

IO_handler::~IO_handler() {}

void IO_handler::sample_hardware()
{
    // Only the fast real-time thread samples hardware and updates the encoder counters
    const float current = read_current();
    const float theta1 = read_encoder_motor();
    const float theta2 = read_encoder_pendulum();

    m_current.store(current, std::memory_order_relaxed);
    m_theta1.store(theta1, std::memory_order_relaxed);
    m_theta2.store(theta2, std::memory_order_relaxed);
}

float IO_handler::read_encoder_motor() { return m_encoder_motor.getAngleRad(); }

// Continuous pendulum angle in radians, zero at the reset position
float IO_handler::read_encoder_pendulum() { return m_encoder_pendulum.getAngleRad(); }

void IO_handler::reset_encoders()
{
    m_encoder_motor.reset();
    m_encoder_pendulum.reset();
}

void IO_handler::write_pwm_motor(float val)
{
    m_pwm.write(val);
    m_pwm_val = val;
}

float IO_handler::get_set_value() const { return m_pwm_val; }

void IO_handler::set_enable_motor(bool en)
{
    // A disable or stop takes precedence over a command already read by the fast loop
    CriticalSectionLock lock;
    m_enable = en && m_motor_command.enable && !is_motor_stop_latched() ? 1 : 0;
}

bool IO_handler::is_motor_stop_latched() const
{
    return m_motor_stop_latched.load(std::memory_order_relaxed);
}

void IO_handler::latch_motor_stop()
{
    m_motor_stop_latched.store(true, std::memory_order_relaxed);
    m_enable = 0;
    m_user_led = 0;
}

float IO_handler::read_current()
{
    const float current = (m_current_sensor.read() * 3.3f - 1.5f) * -1.0f / (50.0f * 7.0e-3f);
    return current * CURRENT_SENSE_GAIN_CORRECTION;
}

void IO_handler::set_dir(uint8_t d) { m_dir = d; }

void IO_handler::set_enable_rtt_do(bool en) { m_rtt_do = en ? 1 : 0; }

void IO_handler::set_enable_frtt_do(bool en) { m_frtt_do = en ? 1 : 0; }

void IO_handler::publish_filtered_measurements(const FilteredMeasurements &measurements)
{
    CriticalSectionLock lock;
    m_filtered_measurements = measurements;
    m_sample_timer.reset();
}

void IO_handler::update()
{
    CriticalSectionLock lock;
    m_student_measurements = m_filtered_measurements;
}

float IO_handler::get_filtered_current() const { return m_student_measurements.current; }

float IO_handler::get_filtered_theta1() const { return m_student_measurements.theta1; }

float IO_handler::get_filtered_theta2() const { return m_student_measurements.theta2; }

float IO_handler::get_filtered_omega1() const { return m_student_measurements.omega1; }

float IO_handler::get_filtered_omega2() const { return m_student_measurements.omega2; }

void IO_handler::set_motor_command(bool enable, float current_request)
{
    CriticalSectionLock lock;
    // Reject a late update or a first enable with stale feedback
    if ((m_motor_command.enable && command_timed_out()) || (enable && sample_timed_out()))
        latch_motor_stop();
    m_motor_command = {enable && !is_motor_stop_latched(), current_request};
    if (!m_motor_command.enable)
        m_enable = 0; // disable immediately, even if the fast loop has stalled
    m_command_timer.reset();
}

bool IO_handler::command_timed_out() const
{
    return m_command_timer.elapsed_time() >= 12ms; // fixed command timeout, independent of the host period
}

bool IO_handler::sample_timed_out() const
{
    return m_sample_timer.elapsed_time() >= 1ms; // ten nominal fast periods
}

void IO_handler::check_motor_timeout()
{
    // Called from the UART ticker interrupt, independent of both worker threads.
    if (m_motor_command.enable && !is_motor_stop_latched() && (sample_timed_out() || command_timed_out()))
        latch_motor_stop();
}

IO_handler::MotorCommand IO_handler::get_motor_command()
{
    CriticalSectionLock lock;
    // The fast loop checks expiry independently of UART progress.
    if (is_motor_stop_latched())
        return {false, 0.0f};
    if (m_motor_command.enable && command_timed_out()) {
        latch_motor_stop();
        return {false, 0.0f};
    }
    return m_motor_command;
}

float IO_handler::get_current() const { return m_current.load(std::memory_order_relaxed); }

float IO_handler::get_theta1() const { return m_theta1.load(std::memory_order_relaxed); }

float IO_handler::get_theta2() const { return m_theta2.load(std::memory_order_relaxed); }

void IO_handler::set_user_led_off() { m_user_led_mode.store(UserLedMode::Off, std::memory_order_relaxed); }

void IO_handler::set_user_led_blinking() { m_user_led_mode.store(UserLedMode::Blink, std::memory_order_relaxed); }

void IO_handler::set_user_led_on() { m_user_led_mode.store(UserLedMode::On, std::memory_order_relaxed); }

IO_handler::UserLedMode IO_handler::get_user_led_mode() const
{
    if (is_motor_stop_latched())
        return UserLedMode::Off;
    return m_user_led_mode.load(std::memory_order_relaxed);
}

void IO_handler::write_user_led(bool on)
{
    CriticalSectionLock lock;
    m_user_led = on && !is_motor_stop_latched() ? 1 : 0;
}

bool IO_handler::get_and_reset_button_state()
{
    // The flag is shared with the debounced interrupt callback
    core_util_critical_section_enter();
    const bool pressed = m_button_pressed;
    m_button_pressed = false;
    core_util_critical_section_exit();
    return pressed;
}

void IO_handler::button_pressed() { m_button_pressed = true; }
