#pragma once

#include <atomic>
#include <cstdint>

#include "LinearCharacteristics.h"
#include "mbed.h"

class IO_handler
{
public:
    IO_handler();          // default constructor
    virtual ~IO_handler(); // destructor

    float read_ain1();      // read analog input 1
    float read_ain2();      // read analog input 2
    void write_aout(float); // write analog output
    float get_set_value() const;
    void write_dout(bool);

private:
    AnalogOut m_a_out;
    AnalogIn m_a_in1;
    AnalogIn m_a_in2;
    DigitalOut m_d_out;
    // Shared with the UART sender; each value is read independently
    std::atomic<float> m_set_value{0.0f};
    // --- P1, AUFGABE 1.6 & 1.7 ---
    // Map between hardware and normalized controller values
    LinearCharacteristics m_lc_out, m_lc_in;
};
