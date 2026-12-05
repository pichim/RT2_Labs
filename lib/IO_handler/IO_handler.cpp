#include "IO_handler.h"

#include <cstdint>

// constructors
IO_handler::IO_handler()
    : m_a_out(PA_4)
    , m_a_in1(PB_0)
{
    m_lc_in.init(0.0f, 1.0f, 0.0f, 3.3f);
    m_lc_out.init(0.0f, 3.3f, 0.0f, 1.0f);
}

IO_handler::~IO_handler() {}

// Read the measured voltage in volts
// float IO_handler::read_ain1() { return m_a_in1.read(); }

float IO_handler::read_ain1() { return m_lc_in(m_a_in1.read()); }

void IO_handler::write_aout(float output)
{
    // Map the voltage command to the DAC range
    // m_a_out.write(output);
    m_a_out.write(m_lc_out(output));

    m_set_value.store(output, std::memory_order_relaxed);
}

float IO_handler::get_set_value() const { return m_set_value.load(std::memory_order_relaxed); }
