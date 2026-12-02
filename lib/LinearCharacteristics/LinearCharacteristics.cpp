#include "LinearCharacteristics.h"

using namespace std;

LinearCharacteristics::LinearCharacteristics(float gain, float offset) { init(gain, offset); }

// --- P1, AUFGABE 1.5 ---
// Construct the mapping from the input and output ranges
LinearCharacteristics::LinearCharacteristics(float xmin, float xmax, float ymin, float ymax)
{
    init(xmin, xmax, ymin, ymax);
}

LinearCharacteristics::~LinearCharacteristics() {}

void LinearCharacteristics::init(float gain, float offset)
{
    m_gain = gain;
    m_offset = offset;
    m_ulim = 999999.0f;  // a large number
    m_llim = -999999.0f; // a large neg. number
}

void LinearCharacteristics::init(float xmin, float xmax, float ymin, float ymax)
{
    // --- P1, AUFGABE 1.5 ---
    // Calculate gain and offset from the input and output ranges
    m_gain = (ymax - ymin) / (xmax - xmin);
    m_offset = xmin - ymin / m_gain;
    m_ulim = 999999.0f;  // a large number
    m_llim = -999999.0f; // a large neg. number
}

float LinearCharacteristics::evaluate(float x)
{
    // --- P1, AUFGABE 1.3 ---
    // Apply the gain and offset: y(x) = gain * (x - offset)
    // return x;
    float ret_val = m_gain * (x - m_offset);

    // --- P1, AUFGABE 1.4 ---
    // Clamp the result to the configured output limits
    if (ret_val > m_ulim)
        return m_ulim;
    else if (ret_val < m_llim)
        return m_llim;
    return ret_val;
}

void LinearCharacteristics::set_limits(float ll, float ul)
{
    m_llim = ll;
    m_ulim = ul;
}
