#pragma once

#include <atomic>
#include <cstdint>

#include "DebounceIn.h"
#include "Encoder.h"
#include "FastPWM.h"
#include "mbed.h"

#define CURRENT_SENSE_GAIN_CORRECTION 1.07f // HS26 current measurement calibration

//  1 Encoder Motor A            PA_6  - ok
//  2 Encoder Motor B            PC_7  - ok
//  3 Encoder Pendel A           PB_6  - ok
//  4 Encoder Pendel B           PB_7  - ok
//  5 PWM Motor                  PB_15 - ok
//  6 DIR Motor                  PB_14 - ok
//  7 Enable Motor               PB_9  - ok
//  8 Strommessung Motor         PA_7  - ok
//  9 Fehler Motor (Statusflag)  PB_8  - untested, TODO: Make use of this flag
// 10 Real-time thread DO        PB_4  - ok
// 11 Fast real-time thread DO   PB_5  - ok

class IO_handler
{
public:
    struct FilteredMeasurements {
        float current; // filtered measured current [A]
        float theta1;  // continuous arm angle [rad]
        float theta2;  // continuous pendulum angle [rad]
        float omega1;  // arm velocity [rad/s]
        float omega2;  // pendulum velocity [rad/s]
    };

    struct MotorCommand {
        bool enable;
        float current_request; // requested current [A]
    };

    enum class UserLedMode : uint8_t { Off, Blink, On };

    IO_handler();
    virtual ~IO_handler();

    // Latch one filtered snapshot for the communication thread and its getters
    void update();
    float get_filtered_current() const;
    float get_filtered_theta1() const;
    float get_filtered_theta2() const;
    float get_filtered_omega1() const;
    float get_filtered_omega2() const;

    void sample_hardware(); // Called by fast_realtime_thread
    float read_encoder_motor();
    float read_encoder_pendulum();
    void reset_encoders();
    void write_pwm_motor(float val);
    float get_set_value() const;
    void set_enable_motor(bool en);
    bool is_motor_stop_latched() const;
    void latch_motor_stop();
    bool command_timed_out() const;
    void check_motor_timeout();
    float read_current();
    void set_dir(uint8_t d);
    void set_enable_rtt_do(bool en);
    void set_enable_frtt_do(bool en);

    // Exchange complete records between the fast and communication threads
    void publish_filtered_measurements(const FilteredMeasurements &measurements);
    void set_motor_command(bool enable, float current_request);
    MotorCommand get_motor_command();

    // Cached telemetry; UART must not read/update the encoder counters itself
    float get_current() const;
    float get_theta1() const;
    float get_theta2() const;

    void set_user_led_off();
    void set_user_led_blinking();
    void set_user_led_on();
    // The fast loop reads the request and drives the physical LED
    UserLedMode get_user_led_mode() const;
    void write_user_led(bool on);
    bool get_and_reset_button_state();

private:
    DebounceIn m_button;
    DebounceIn m_motor_stop_button;
    DigitalOut m_user_led;
    volatile bool m_button_pressed = false;
    std::atomic<bool> m_motor_stop_latched{false};
    // Raw measurements used by the fast thread
    std::atomic<float> m_current{0.0f}, m_theta1{0.0f}, m_theta2{0.0f};
    FilteredMeasurements m_filtered_measurements{}; // Zero pendulum angle is outside the upright capture band
    FilteredMeasurements m_student_measurements{};  // Used only by the communication thread
    Timer m_command_timer;
    Timer m_sample_timer;
    MotorCommand m_motor_command{false, 0.0f};
    std::atomic<UserLedMode> m_user_led_mode{UserLedMode::Off};
    void button_pressed();
    bool sample_timed_out() const;

    Encoder m_encoder_motor;    // Motor encoder
    Encoder m_encoder_pendulum; // Pendulum encoder
    DigitalOut m_enable;        // Disable the bridge before constructing FastPWM
    FastPWM m_pwm;              // PWM for motor
    float m_pwm_val;            // stored PWM value
    DigitalOut m_dir;           // Direction for motor
    AnalogIn m_current_sensor;  // Current sensing
    DigitalIn m_fault;          // Fault status flag
    DigitalOut m_rtt_do;        // Real-time thread debug output
    DigitalOut m_frtt_do;       // Fast real-time thread debug output
};
