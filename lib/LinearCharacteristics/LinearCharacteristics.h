#pragma once

class LinearCharacteristics
{
public:
    LinearCharacteristics() {};          // default constructor
    LinearCharacteristics(float, float); // constructor with gain and offset
    // --- P1, AUFGABE 1.5 ---
    // Input and output ranges
    LinearCharacteristics(float, float, float, float); // Input and output ranges
    virtual ~LinearCharacteristics();                  // destructor

    float operator()(float x) { return evaluate(x); }

    void init(float, float);               // set gain and offset
    void init(float, float, float, float); // Set gain and offset from the input and output ranges
    float evaluate(float);                 // calculate y(x)
    void set_limits(float, float);

private:
    float m_gain{0.0f};
    float m_offset{0.0f};
    float m_ulim{0.0f};
    float m_llim{0.0f};
};
