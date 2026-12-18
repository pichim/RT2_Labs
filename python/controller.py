"""Button arming, upright capture and state feedback for the rotary pendulum."""

from math import atan2, cos, isfinite, radians, sin

INIT, ARMED, BALANCE, LOCKED_OUT = range(4)

# K and V include the motor constant. The current request is in amperes.
# x = (arm angle, pendulum error from upright, arm velocity, pendulum velocity).
K = (-0.447213595, 3.437582984, -0.155543856, 0.303057827)
V = -0.447213595
I_MAX = 0.5  # A before friction compensation. Keep aligned with realtime_thread.cpp.
PHI2_ENABLE = radians(10)
PHI2_DISABLE = radians(30)


def shortangle(angle):
    return atan2(sin(angle), cos(angle))


def controller(state, x, w, button, stopped):
    """Return the next state and current request before friction compensation [A]."""
    if len(K) != 4 or not all(map(isfinite, (*K, V))):
        raise ValueError("Expected four finite feedback gains K and a finite reference gain V")

    if stopped or len(x) != 4 or not isfinite(w) or not all(map(isfinite, x)):
        state = LOCKED_OUT
    elif state == INIT:
        if button:
            state = ARMED
    elif state == ARMED:
        if button:
            state = INIT
        elif abs(x[1]) <= PHI2_ENABLE:
            state = BALANCE
    elif state == BALANCE:
        if abs(x[1]) >= PHI2_DISABLE:
            state = LOCKED_OUT
        elif button:
            state = INIT

    if state != BALANCE:
        return state, 0.0

    # State feedback for the next sample. Check the result before limiting the current.
    i_des = V * w - sum(k * value for k, value in zip(K, x))
    if not isfinite(i_des):
        return LOCKED_OUT, 0.0
    return state, max(-I_MAX, min(i_des, I_MAX))
