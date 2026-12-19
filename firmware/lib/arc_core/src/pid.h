/**
 * @file pid.h
 * @brief PID with clamping anti-windup and filtered derivative-on-measurement.
 */
#pragma once

namespace arc {

struct PIDController {
    float kp = 0, ki = 0, kd = 0;
    float outMin = -1, outMax = 1;
    float integralMin = -1, integralMax = 1;
    float dFilterAlpha = 0.25f;  // low-pass coefficient [0..1] for the derivative

    float integral = 0;
    float prevMeasurement = 0;
    float filteredDerivative = 0;
    bool  initialized = false;

    void init(float p, float i, float d, float minOut, float maxOut, float alpha = 0.25f) {
        kp = p;
        ki = i;
        kd = d;
        outMin = minOut;
        outMax = maxOut;
        integralMin = minOut * 0.75f;
        integralMax = maxOut * 0.75f;
        dFilterAlpha = alpha;
        reset();
    }

    void reset() {
        integral = 0;
        prevMeasurement = 0;
        filteredDerivative = 0;
        initialized = false;
    }

    float compute(float setpoint, float measurement, float dt) {
        const float error = setpoint - measurement;
        const float pTerm = kp * error;

        integral += ki * error * dt;
        if (integral > integralMax) integral = integralMax;
        else if (integral < integralMin) integral = integralMin;

        // Derivative on measurement avoids a kick when the setpoint steps.
        float dTerm = 0;
        if (initialized && dt > 0) {
            const float raw = -(measurement - prevMeasurement) / dt;
            filteredDerivative = dFilterAlpha * raw + (1.0f - dFilterAlpha) * filteredDerivative;
            dTerm = kd * filteredDerivative;
        } else {
            initialized = true;
        }
        prevMeasurement = measurement;

        float out = pTerm + integral + dTerm;
        if (out > outMax) out = outMax;
        else if (out < outMin) out = outMin;
        return out;
    }
};

}  // namespace arc
