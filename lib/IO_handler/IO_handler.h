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
    void write_aout(float); // write analog output
    float get_set_value() const;

private:
    AnalogOut m_a_out;
    AnalogIn m_a_in1;
    // Shared with the UART sender; each value is read independently
    std::atomic<float> m_set_value{0.0f};
    // Map between normalized hardware values and volts
    LinearCharacteristics m_lc_out, m_lc_in;
};
