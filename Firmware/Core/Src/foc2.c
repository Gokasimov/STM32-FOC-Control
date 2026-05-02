/*
 * foc2.c
 *
 * Created on: Apr 14, 2026
 * Author: fgok5
 *
 * @brief — Field-Oriented Control Implementation
 *
 * Contains the complete FOC pipeline: ADC calibration, two-point sensor
 * alignment, open-loop voltage injection, and closed-loop current + speed
 * control. All time-critical code runs from the injected ADC ISR callback
 * via FOC_Routine().
 */

#include "foc2.h"
#include "config2.h"
#include "main.h"   /* STM32 HAL types and TIM1 register definitions */
#include <math.h>   /* fmodf, fabsf                                  */
#include <stddef.h>
#include <string.h> /* memset                                        */

extern SPI_HandleTypeDef hspi1; /* PA5=CLK, PA6=MISO, PA7=MOSI              */
extern TIM_HandleTypeDef htim1; /* 40 kHz centre-aligned, ARR=1875           */
extern ADC_HandleTypeDef hadc1; /* Injected mode, TRGO2 trigger              */

/*
 * PRIVATE HELPER FUNCTIONS
 */

/**
 * @brief Symmetric float clamp.
 * Compiles to VMAXNM/VMINNM on the Cortex-M4 FPU — no branches.
 */
static inline float fclamp(float x, float lo, float hi)
{
    return (x < lo) ? lo : (x > hi) ? hi : x;
}

/**
 * @brief Wrap any float angle into [0, 2π).
 * fmodf handles large accumulated angles robustly;
 * the if-statement corrects negative fmodf results.
 */
static inline float wrap_2pi(float a)
{
    a = fmodf(a, FOC_TWO_PI);
    if (a < 0.0f) { a += FOC_TWO_PI; }
    return a;
}

/**
 * @brief Compute sin and cos using the hardware CORDIC accelerator (~12 cycles).
 *
 * The CORDIC peripheral must be configured before FOC_Init() is called:
 *   CORDIC->CSR = 0x00080050
 *   (NRES=1 → two results; NARGS=0 → one input; PRECISION=5)
 *
 * Input angle is normalised from [−π, π) to the Q1.31 format expected
 * by the CORDIC: θ_Q31 = θ_rad × (1 / π) × 2^31.
 * Output is converted back to float: value = Q31 × (1 / 2^31).
 * Division is avoided by using the pre-computed reciprocals.
 *
 * @param foc        Pointer to the FOC state object (sin/cos written here).
 * @param angle_rad  Electrical angle in radians; must be in [0, 2π).
 */

static inline void FOC_Calculate_SinCos_CORDIC(FOC_State_t *foc, float angle_rad)
{
    /* Remap [0, 2π) to [−π, π) for the CORDIC input range. */
    float angle_norm = angle_rad;
    if (angle_norm > 3.14159265f) {
        angle_norm -= (2.0f * 3.14159265f);
    }

    /* Normalise to Q1.31: multiply by (1/π × 2^31). No division used. */
    int32_t theta_q31 = (int32_t)(angle_norm * 0.318309886f * 2147483648.0f);
    CORDIC->WDATA = theta_q31;

    /* Read cosine then sine (NRES=1 produces two sequential results). */
    int32_t cos_q31 = (int32_t)CORDIC->RDATA;
    int32_t sin_q31 = (int32_t)CORDIC->RDATA;

    /* Convert Q1.31 back to float: multiply by (1 / 2^31). No division used. */
    foc->transform.cos_theta = (float)cos_q31 * 4.65661287e-10f;
    foc->transform.sin_theta = (float)sin_q31 * 4.65661287e-10f;
}



/*
 * BUS VOLTAGE
 */

/**
 * @brief Convert a raw ADC reading to bus voltage and update PI output limits.
 *
 * Reads the resistor-divider (22 kΩ / 3.3 kΩ) ADC result, applies an IIR
 * low-pass filter (α = 0.05), and primes the filter to the instantaneous
 * value on the first call (when bus_voltage == 0). Sets FOC_STATE_FAULT on
 * over/under-voltage. Updates inv_vbus and the PI clamp limits to track the
 * live bus voltage.
 *
 * @param foc       Pointer to the FOC state object.
 * @param vbus_raw  Raw 12-bit ADC count from the voltage divider channel.
 */

void FOC_Update_VBUS(FOC_State_t *foc, uint16_t vbus_raw)
{
    /* 1. Convert raw count to the actual bus voltage. */
    foc->v_pin       = ((float)vbus_raw / 4096.0f) * 3.3f;     /* ADC → pin voltage [V]  */
    foc->current_vbus = foc->v_pin * (25.3f / 3.3f);           /* Apply divider ratio     */

    /* 2. IIR filter — prime to instantaneous value on first call to avoid
     *    a slow warm-up from zero that would trigger false under-voltage. */
    if (foc->bus_voltage < 1.0f) {
        foc->bus_voltage = foc->current_vbus;
    } else {
        foc->bus_voltage = (0.05f * foc->current_vbus) + (0.95f * foc->bus_voltage);
    }

    /* 3. Over/under-voltage protection. */
    if (foc->bus_voltage > 16.0f) {
        foc->fault_code |= (uint32_t)FOC_FAULT_OVERVOLTAGE;
        foc->state = FOC_STATE_FAULT;
    } else if (foc->bus_voltage < 9.0f) {
        foc->fault_code |= (uint32_t)FOC_FAULT_UNDERVOLTAGE;
        foc->state = FOC_STATE_FAULT;
    }

    /* 4. Update pre-computed reciprocal and PI voltage limits.
     *    inv_vbus prevents a run-time division inside FOC_SVPWM(). */
    foc->inv_vbus      = 1.0f / foc->bus_voltage;
    foc->v_lim         = foc->bus_voltage * FOC_ONE_DIV_SQRT3; /* Inscribed circle limit  */
    foc->pi_id.out_min = -foc->v_lim;
    foc->pi_id.out_max =  foc->v_lim;
    foc->pi_iq.out_min = -foc->v_lim;
    foc->pi_iq.out_max =  foc->v_lim;
}

/*
 * CURRENT SENSING
 */

/**
 * @brief Read injected ADC results and convert to phase currents in Amperes.
 *
 * Reads JDR1 (phase A) and JDR2 (phase B) directly from the ADC register
 * for minimum latency, subtracts the zero-current calibration offset, and
 * applies the adc_to_amps scale factor. Phase C is reconstructed via KCL.
 * Over-current protection is active only in OPEN_LOOP and CLOSED_LOOP states
 * to prevent false faults during calibration when offsets are not yet valid.
 *
 * @param foc  Pointer to the FOC state object.
 */
void FOC_Read_Currents(FOC_State_t *foc)
{
    foc->current_sensor.adc_raw_a = (uint16_t)ADC1->JDR1;
    foc->current_sensor.adc_raw_b = (uint16_t)ADC1->JDR2;

    /* Convert raw counts to Amperes using the calibrated zero-current offset. */
    foc->current_sensor.Ia = -(((float)foc->current_sensor.adc_raw_a - foc->current_sensor.offset_a) * foc->current_sensor.adc_to_amps);
    foc->current_sensor.Ib = -(((float)foc->current_sensor.adc_raw_b - foc->current_sensor.offset_b) * foc->current_sensor.adc_to_amps);
    foc->current_sensor.Ic = -(foc->current_sensor.Ia + foc->current_sensor.Ib);

    /* Over-current protection — enabled only when offsets are valid.
     * During calibration the offsets are being accumulated, so raw
     * converted values would appear as large currents and cause false faults. */
    if (foc->state == FOC_STATE_OPEN_LOOP || foc->state == FOC_STATE_CLOSED_LOOP) {

        float abs_a = fabsf(foc->current_sensor.Ia);
        float abs_b = fabsf(foc->current_sensor.Ib);

        if (abs_a > foc->current_sensor.overcurrent_limit_a ||
            abs_b > foc->current_sensor.overcurrent_limit_a) {

            TIM1->BDTR &= ~TIM_BDTR_MOE_Msk;  /* Hardware gate driver disable */
            foc->fault_code |= (uint32_t)FOC_FAULT_OVERCURRENT;
            foc->state = FOC_STATE_FAULT;
        }
    }
}

/* =========================================================
 * ENCODER — BARE-METAL SPI (TRIGGER + READ)
 /

/**
 * @brief Assert CS and send the ANGLECOM SPI command (bare-metal, < 10 cycles).
 *
 * Enables SPI1, drives CS low via the GPIO BSRR register (no HAL overhead),
 * and writes the 16-bit ANGLECOM command directly to the SPI data register.
 * The hardware clock begins immediately. FOC_Update_Angle() must be called
 * later — after the ADC current conversion — to collect the reply.
 *
 * @param foc  Pointer to the FOC state object.
 */
void FOC_Trigger_Angle(FOC_State_t *foc)
{
    /* Force SPI enabled in case HAL put it to sleep between calls. */
    SPI1->CR1 |= SPI_CR1_SPE;

    /* Drive CS low via atomic bit-set/reset register — 10× faster than HAL. */
    CS_GPIO_Port->BSRR = (uint32_t)CS_Pin << 16U;

    /* Write the 16-bit ANGLECOM read command; hardware clock starts now. */
    *((__IO uint16_t *)&SPI1->DR) = 0xFFFF;
}


/**
 * @brief Poll for SPI completion and update all angle fields (bare-metal).
 *
 * Waits on the RXNE flag (typically already set by the time this is called,
 * because the ADC current read fills the inter-frame gap). Reads the 16-bit
 * reply, releases CS, checks the AS5047D error flag, and computes:
 *   1. mech_angle_rad from the 14-bit raw count
 *   2. elec_raw after subtracting the calibration offset
 *   3. predicted_angle with velocity-based delay compensation
 *   4. elec_angle_rad wrapped into [0, 2π)
 *
 * @param foc  Pointer to the FOC state object.
 */
void FOC_Update_Angle(FOC_State_t *foc)
{
    uint32_t timeout = 5000;

    /* Wait for the 16-bit SPI reception to complete. */
    while (!(SPI1->SR & SPI_SR_RXNE)) {
        if (--timeout == 0) {
            foc->fault_code |= FOC_FAULT_ENCODER_LOSS;
            foc->state = FOC_STATE_FAULT;
            TIM1->BDTR &= ~TIM_BDTR_MOE_Msk;
            return;
        }
    }

    /* Read received data and release CS. */
    uint16_t raw_rx = *((__IO uint16_t *)&SPI1->DR);
    CS_GPIO_Port->BSRR = CS_Pin;

    /* Check the AS5047D error flag (bit 14). */
    foc->angle_sensor.spi_error_flag = (raw_rx & AS5047D_EF_BIT) ? 1u : 0u;
    if (foc->angle_sensor.spi_error_flag) {
        return; /* Keep the previous angle; do not poison the controller. */
    }

    /* Extract the 14-bit angle and convert to mechanical angle in radians. */
    foc->angle_sensor.raw_angle      = (raw_rx & AS5047D_ANGLE_MASK);
    foc->angle_sensor.mech_angle_rad = (float)foc->angle_sensor.raw_angle * (FOC_TWO_PI / 16384.0f);

    /* Apply encoder offset and pole-pair scaling to get electrical angle. */
    foc->angle_sensor.elec_raw = (foc->angle_sensor.mech_angle_rad - foc->angle_sensor.angle_offset_rad)
                                 * (float)foc->angle_sensor.pole_pairs;

    /* Predict the angle at the PWM midpoint using filtered electrical speed
     * and the programmable pipeline delay (system_delay_s). */
    foc->angle_sensor.predicted_angle = foc->angle_sensor.elec_raw
                                      + (foc->speed_loop.elec_speed_filtered_rad_s * foc->angle_sensor.system_delay_s);

    /* Fast wrap into [0, 2π) — fmodf is forbidden on this critical path. */
    float temp_angle = foc->angle_sensor.predicted_angle;
    while (temp_angle >= FOC_TWO_PI) { temp_angle -= FOC_TWO_PI; }
    while (temp_angle < 0.0f)        { temp_angle += FOC_TWO_PI; }
    foc->angle_sensor.elec_angle_rad = temp_angle;
}

/*
 * SPEED ESTIMATION
 */

/**
 * @brief Estimate shaft speed from consecutive electrical angle differences.
 *
 * Runs every ISR cycle at the full FOC rate to capture all angle changes.
 * Angle deltas are accumulated over downsample_ratio cycles and processed
 * once per window to reduce quantisation noise. An IIR low-pass filter
 * then smooths the result. Spike rejection discards estimates that exceed
 * 1.5× the maximum expected electrical speed.
 *
 * Calls FOC_Speed_PI_Controller() at the end of each downsample window.
 *
 * @param foc  Pointer to the FOC state object.
 */
void FOC_Calculate_Speed(FOC_State_t *foc)
{
    /* 1. Compute angle delta and unwrap across the 2π boundary. */
    float current_theta = foc->angle_sensor.elec_angle_rad;
    float delta_theta   = current_theta - foc->speed_loop.prev_elec_angle_rad;
    foc->speed_loop.prev_elec_angle_rad = current_theta;

    while (delta_theta >  FOC_PI_F) delta_theta -= FOC_TWO_PI;
    while (delta_theta < -FOC_PI_F) delta_theta += FOC_TWO_PI;

    /* 2. Accumulate angle delta and ISR count. */
    foc->speed_loop.angle_accumulator += delta_theta;
    foc->speed_loop.accumulator_count++;

    /* 3. Return early if the downsample window has not expired yet. */
    if (foc->speed_loop.accumulator_count < foc->speed_loop.downsample_ratio) {
        return;
    }

    /* ── Below here runs once per downsample window ── */

    /* 4. Compute dt for this window and derive raw electrical speed. */
    float dt_total = foc->Ts * (float)foc->speed_loop.downsample_ratio;

    if (dt_total <= 0.0f) {
        /* Guard against divide-by-zero if Ts was not initialised. */
        foc->speed_loop.angle_accumulator = 0.0f;
        foc->speed_loop.accumulator_count = 0;
        return;
    }

    float raw_omega_elec = foc->speed_loop.angle_accumulator / dt_total;

    /* Reset the accumulator for the next window. */
    foc->speed_loop.angle_accumulator = 0.0f;
    foc->speed_loop.accumulator_count = 0;

    /* 5. Spike rejection — discard estimates > 1.5× max electrical speed.
     *    (2π/60 = 0.104719755 rad·s⁻¹ per RPM) */
    float max_elec_rad_s = (foc->speed_loop.max_speed_rpm * 0.104719755f)
                         * (float)foc->angle_sensor.pole_pairs;

    if (fabsf(raw_omega_elec) > (max_elec_rad_s * 1.5f)) {
        return; /* The angle already tracks correctly; just skip this one estimate. */
    }

    /* 6. Clamp to max electrical speed. */
    if      (raw_omega_elec >  max_elec_rad_s) raw_omega_elec =  max_elec_rad_s;
    else if (raw_omega_elec < -max_elec_rad_s) raw_omega_elec = -max_elec_rad_s;

    /* 7. IIR low-pass filter. */
    float alpha = foc->speed_loop.speed_filter_coeff;
    foc->speed_loop.elec_speed_filtered_rad_s = (alpha * foc->speed_loop.elec_speed_filtered_rad_s)
                                              + ((1.0f - alpha) * raw_omega_elec);

    /* 8. Convert to mechanical speed in RPM and rad/s.
     *    60 / 2π = 9.54929658 */
    foc->speed_loop.mech_speed_rad_s         = foc->speed_loop.elec_speed_filtered_rad_s
                                             / (float)foc->angle_sensor.pole_pairs;
    foc->speed_loop.mech_speed_filtered_rpm  = foc->speed_loop.mech_speed_rad_s * 9.54929658f;

    /* Unfiltered estimate for observation only (Live Expressions). */
    foc->speed_loop.mech_speed_rpm = raw_omega_elec
                                   * (9.54929658f / (float)foc->angle_sensor.pole_pairs);

    /* 9. Run the outer speed PI controller now that the speed estimate is fresh. */
    FOC_Speed_PI_Controller(foc);
}

/*
 * COORDINATE TRANSFORMS
 */

/**
 * @brief Amplitude-invariant Clarke transform followed by Park transform.
 *
 * Clarke (αβ stationary frame):
 *   I_alpha = Ia
 *   I_beta  = (Ia + 2·Ib) / √3
 *
 * Park (dq rotating frame):
 *   Id =  I_alpha·cos(θ) + I_beta·sin(θ)
 *   Iq = −I_alpha·sin(θ) + I_beta·cos(θ)
 *
 * sin_theta and cos_theta must be pre-computed by FOC_Calculate_SinCos_CORDIC()
 * before this function is called.
 *
 * @param foc  Pointer to the FOC state object.
 */
void FOC_Clarke_Park(FOC_State_t *foc)
{
    /* Cache inputs into local FPU registers to avoid repeated RAM reads. */
    float ia    = foc->current_sensor.Ia;
    float ib    = foc->current_sensor.Ib;
    float cos_t = foc->transform.cos_theta;
    float sin_t = foc->transform.sin_theta;

    /* Clarke transform. */
    float i_alpha = ia;
    float i_beta  = (ia + 2.0f * ib) * FOC_ONE_DIV_SQRT3;

    /* Park transform — write results to the state object. */
    foc->transform.I_alpha = i_alpha;
    foc->transform.I_beta  = i_beta;
    foc->transform.Id      = (i_alpha * cos_t) + (i_beta * sin_t);
    foc->transform.Iq      = (i_beta  * cos_t) - (i_alpha * sin_t);
}

/**
 * @brief Inverse Park transform: dq voltage demands → αβ voltage vectors.
 *
 *   V_alpha = Vd·cos(θ) − Vq·sin(θ)
 *   V_beta  = Vd·sin(θ) + Vq·cos(θ)
 *
 * sin_theta/cos_theta are read from the transform struct, where they were
 * stored by FOC_Calculate_SinCos_CORDIC() earlier in the same ISR cycle.
 *
 * @param foc  Pointer to the FOC state object.
 */
void FOC_Inverse_Park(FOC_State_t *foc)
{
    float vd    = foc->transform.Vd;
    float vq    = foc->transform.Vq;
    float cos_t = foc->transform.cos_theta;
    float sin_t = foc->transform.sin_theta;

    foc->transform.V_alpha = (vd * cos_t) - (vq * sin_t);
    foc->transform.V_beta  = (vd * sin_t) + (vq * cos_t);
}


/*
 * SPACE VECTOR PWM
 */

/**
 * @brief Min-max zero-sequence SVPWM.
 *
 * Converts (V_alpha, V_beta) into three normalised duty cycles [0, 1].
 * Method: min-max zero-sequence injection — mathematically equivalent to
 * sector-based SVPWM with no sector lookup table, no trigonometric
 * functions, and no branchy conditionals. Efficient on Cortex-M4 FPU.
 *
 * Step 1 — Circular saturation (inscribed circle):
 *   Maximum linear modulation boundary = Vbus / √3.
 *   If |V_ref| > Vbus/√3, scale the vector down to the boundary.
 *
 * Step 2 — Inverse Clarke (αβ → three reference phase voltages):
 *   Va =  V_alpha
 *   Vb = −V_alpha/2 + (√3/2)·V_beta
 *   Vc = −V_alpha/2 − (√3/2)·V_beta
 *
 * Step 3 — Zero-sequence injection (SVPWM centring):
 *   V_offset = −(V_min + V_max) / 2
 *   Va += V_offset,  Vb += V_offset,  Vc += V_offset
 *   This centres the three references, minimising switching losses.
 *
 * Step 4 — Normalise to duty cycle:
 *   duty = V_phase / Vbus + 0.5   → range [0, 1] guaranteed after saturation.
 *
 * @param foc  Pointer to the FOC state object.
 */
void FOC_SVPWM(FOC_State_t *foc)
{
    /* Cache frequently used values into local FPU registers. */
    float v_alpha  = foc->transform.V_alpha;
    float v_beta   = foc->transform.V_beta;
    float vbus     = foc->bus_voltage;
    float inv_vbus = foc->inv_vbus; /* Pre-computed — avoids run-time division. */

    /* Step 1: Magnitude and circular saturation. */
    float v_sq_sum = (v_alpha * v_alpha) + (v_beta * v_beta);
    float v_mag;
    arm_sqrt_f32(v_sq_sum, &v_mag); /* CMSIS-DSP hardware square root */

    float v_max_lin = vbus * FOC_ONE_DIV_SQRT3;

    if (v_mag > v_max_lin) {
        /* One mandatory division — unavoidable for normalisation. */
        float scale = v_max_lin / v_mag;
        v_alpha *= scale;
        v_beta  *= scale;
        /* Propagate back so downstream consumers see the clamped vector. */
        foc->transform.V_alpha = v_alpha;
        foc->transform.V_beta  = v_beta;
    }

    /* Step 2: Inverse Clarke — αβ to three phase reference voltages. */
    float va = v_alpha;
    float vb = (-0.5f * v_alpha) + (FOC_SQRT3_DIV2 * v_beta);
    float vc = (-0.5f * v_alpha) - (FOC_SQRT3_DIV2 * v_beta);

    /* Step 3: Zero-sequence injection (saddle / min-max centring). */
    float v_min = va;
    if (vb < v_min) v_min = vb;
    if (vc < v_min) v_min = vc;

    float v_max = va;
    if (vb > v_max) v_max = vb;
    if (vc > v_max) v_max = vc;

    float v_offset = -0.5f * (v_min + v_max);
    va += v_offset;
    vb += v_offset;
    vc += v_offset;

    /* Step 4: Store intermediate phase voltages and normalise to duty cycle. */
    foc->svpwm.Va     = va;
    foc->svpwm.Vb     = vb;
    foc->svpwm.Vc     = vc;
    foc->svpwm.duty_a = (va * inv_vbus) + 0.5f;
    foc->svpwm.duty_b = (vb * inv_vbus) + 0.5f;
    foc->svpwm.duty_c = (vc * inv_vbus) + 0.5f;
}

/**
 * @brief Write the computed duty cycles to TIM1 compare registers.
 *
 * Converts normalised duty cycles [0.0, 1.0] to integer CCR counts
 * [0, ARR] and writes directly to TIM1_CCR1/CCR2/CCR3 with no HAL
 * overhead. Values are clamped to ARR as a final guard.
 *
 * @param foc  Pointer to the FOC state object.
 */
void FOC_Update_PWM(FOC_State_t *foc)
{
    uint32_t ccr1 = (uint32_t)(foc->svpwm.duty_a * (float)foc->arr_val);
    uint32_t ccr2 = (uint32_t)(foc->svpwm.duty_b * (float)foc->arr_val);
    uint32_t ccr3 = (uint32_t)(foc->svpwm.duty_c * (float)foc->arr_val);

    /* Guard clamp — duty cycles are guaranteed in range after SVPWM saturation,
     * but this prevents CCR > ARR if a floating-point rounding edge case occurs. */
    if (ccr1 > foc->arr_val) ccr1 = foc->arr_val;
    if (ccr2 > foc->arr_val) ccr2 = foc->arr_val;
    if (ccr3 > foc->arr_val) ccr3 = foc->arr_val;

    TIM1->CCR1 = ccr1;
    TIM1->CCR2 = ccr2;
    TIM1->CCR3 = ccr3;
}

/*
 * OPEN-LOOP TEST
 */

/**
 * @brief Voltage-mode V/f open-loop test for hardware validation.
 *
 * Increments the open-loop electrical angle by 2π × speed_hz × Ts each ISR
 * cycle and applies Vd = 0, Vq = target_voltage. No current or position
 * feedback is used. The angle is wrapped without fmodf for FPU efficiency.
 *
 * @param foc            Pointer to the FOC state object.
 * @param target_voltage Peak q-axis voltage amplitude [V].
 * @param speed_hz       Electrical rotation frequency [Hz].
 */
void FOC_Open_Loop_Test(FOC_State_t *foc, float target_voltage, float speed_hz)
{
    float new_angle = foc->open_loop_angle_rad + (FOC_TWO_PI * speed_hz * foc->Ts);

    /* Fast wrap — fmodf is forbidden on this critical path. */
    while (new_angle >= FOC_TWO_PI) new_angle -= FOC_TWO_PI;
    while (new_angle <  0.0f)       new_angle += FOC_TWO_PI;

    foc->open_loop_angle_rad = new_angle;
    foc->transform.Vd        = 0.0f;
    foc->transform.Vq        = target_voltage;
}

/*
 * INITIALISATION
 */

/**
 * @brief Initialise the FOC_State_t object with hardware parameters.
 *
 * Zeros the entire struct (all floats → 0.0f, enums → 0, pointers → NULL),
 * then writes every field that must start with a non-zero value. Configures
 * the CORDIC peripheral for sin/cos operation in Q1.31 format with two
 * sequential outputs (cosine then sine).
 *
 * Must be called after FOC_Update_VBUS() so that bus_voltage is already
 * primed, and before starting the TIM1 PWM outputs.
 *
 * @param foc       Pointer to the FOC state object to initialise.
 * @param arr_val   TIM1 ARR value (1875 for 40 kHz centre-aligned).
 * @param pwm_freq  PWM switching frequency [Hz] (40000.0f).
 */
void FOC_Init(FOC_State_t *foc, uint32_t arr_val, float pwm_freq)
{
    /* Zero the entire struct. Fields not explicitly set below are safe at 0. */
    memset(foc, 0, sizeof(FOC_State_t));

    /* CORDIC configuration (must match FOC_Calculate_SinCos_CORDIC assumptions):
     *   Bit 19 (NRES)      = 1  → return two results (cosine, then sine)
     *   Bit 20 (NARGS)     = 0  → one input argument (angle)
     *   Bits 4–7 (PRECISION)= 5 → sufficient precision for motor control
     *   Effective CSR value = 0x00080050                                    */
    CORDIC->CSR = 0x00080050;

    /* Global timing. */
    foc->arr_val     = 1875;            /* Fixed for 40 kHz centre-aligned   */
    foc->bus_voltage = 0;               /* Primed by FOC_Update_VBUS()       */
    foc->pwm_freq_hz = 40000;
    foc->Ts          = 1.0f / pwm_freq; /* 25 µs at 40 kHz                  */

    /* Angle sensor. */
    foc->angle_sensor.pole_pairs        = FOC_MOTOR_POLE_PAIRS; /* 7        */
    foc->angle_sensor.angle_offset_rad  = 0.0f;

    /* Current sensor.
     * offset_a/b are filled by FOC_STATE_ADC_CALIB; they start at 0.
     * adc_to_amps = VREF / (Gain × Rshunt × ADC_RES) ≈ 0.01343 A/count */
    foc->current_sensor.adc_to_amps          = FOC_I_SCALE_A_PER_LSB;
    foc->current_sensor.overcurrent_limit_a  = FOC_I_MAX_A;

    /* Current PI gains — initial values from config2.h; tune on the bench. */
    float v_lim = foc->bus_voltage * FOC_ONE_DIV_SQRT3;

    foc->pi_id.Kp      = FOC_PI_ID_KP;
    foc->pi_id.Ki      = FOC_PI_ID_KI;
    foc->pi_id.out_min = -v_lim;
    foc->pi_id.out_max =  v_lim;

    foc->pi_iq.Kp      = FOC_PI_IQ_KP;
    foc->pi_iq.Ki      = FOC_PI_IQ_KI;
    foc->pi_iq.out_min = -v_lim;
    foc->pi_iq.out_max =  v_lim;

    /* Speed PI — conservative initial gains; output is in Amps (Iq reference).
     * Integrator windup is dangerous at high speed before the loop is characterised. */
    foc->pi_speed.Kp      = FOC_PI_SPEED_KP;
    foc->pi_speed.Ki      = FOC_PI_SPEED_KI;
    foc->pi_speed.out_min = -10.0f;  /* [A] — 10 A max braking torque (unused in uni-directional mode) */
    foc->pi_speed.out_max =  10.0f;  /* [A] — 10 A max driving torque */

    /* Speed loop defaults. */
    foc->speed_loop.max_speed_rpm          = 12000.0f;
    foc->speed_loop.target_speed_rpm       = 0.0f;
    foc->speed_loop.Iq_ref                 = 0.0f;
    foc->speed_loop.Id_ref                 = 0.0f;
    foc->speed_loop.downsample_ratio       = 400; /* 400 × 25 µs = 10 ms speed update rate */
    foc->speed_loop.speed_filter_coeff     = 0.95f;
    foc->angle_sensor.system_delay_s       = 0.0f;

    /* Alignment parameters.
     * align_voltage: conservative d-axis lock voltage — increase if motor fails to lock.
     * align_ticks: 0.5 s total (both phases) at 40 kHz → 20 000 ticks.
     * Motor τ = L/R = 3.08 µH / 0.15 Ω ≈ 20.5 µs, so 250 ms per phase is massively
     * overdamped — the rotor will be settled long before the phase expires.             */
    foc->align_voltage = 1.0f;
    foc->align_ticks   = (uint32_t)(0.5f / foc->Ts); /* 20 000 ISR ticks */

    /* Open-loop defaults (safe starting values for the first spin-up). */
    foc->open_loop_voltage   = 6.5f;  /* 1 V — very conservative first run */
    foc->open_loop_speed_hz  = 10.0f;  /* 5 Hz electrical → very slow spin  */
    foc->open_loop_angle_rad = 0.0f;

    /* Start in ADC calibration — transitions automatically to ALIGNMENT on completion. */
    foc->state      = FOC_STATE_ADC_CALIB;
    foc->fault_code = (uint32_t)FOC_FAULT_NONE;
}


/*
 * ALIGNMENT
 */

/**
 * @brief Two-point rotor alignment to capture the encoder zero offset.
 *
 * Divides align_ticks into two equal phases:
 *
 *   Phase 1 (ticks 0 … phase_ticks−1):
 *     Apply Vd = align_voltage at θ_elec = 0° (sin=0, cos=1).
 *     Record mech_angle_rad at the end → offset1_rad.
 *
 *   Phase 2 (ticks phase_ticks … 2×phase_ticks−1):
 *     Apply Vd = align_voltage at θ_elec = 90° (sin=1, cos=0).
 *     Record mech_angle_rad at the end → offset2_rad.
 *
 * On completion:
 *   - Checks actual mechanical delta against expected (π/2 / pole_pairs).
 *   - Sets FOC_FAULT_ALIGN_REVERSE if the rotor moved backwards.
 *   - Sets FOC_FAULT_ALIGN_FAILED  if the displacement was too small.
 *   - Averages the two offset readings (corrected for cogging) to obtain
 *     angle_offset_rad, then transitions to FOC_STATE_CLOSED_LOOP.
 *
 * @param foc  Pointer to the FOC state object.
 */
void FOC_Align_Sensor(FOC_State_t *foc)
{
    uint32_t phase_ticks = foc->align_ticks / 2;

    /* ── Phase 1: Lock rotor at electrical 0° ── */
    if (foc->align_counter < phase_ticks) {

        foc->transform.sin_theta = 0.0f;
        foc->transform.cos_theta = 1.0f;
        foc->transform.Vd        = foc->align_voltage;
        foc->transform.Vq        = 0.0f;
        foc->align_counter++;

        /* Capture the mechanical angle at the end of Phase 1. */
        if (foc->align_counter == phase_ticks) {
            /* Angle was already read by FOC_Update_Angle() in FOC_Routine(). */
            foc->angle_sensor.offset1_rad = foc->angle_sensor.mech_angle_rad;
        }
    }

    /* ── Phase 2: Lock rotor at electrical 90° ── */
    else if (foc->align_counter < (2u * phase_ticks)) {

        /* sin=1, cos=0 → net torque in the 90° direction. */
        foc->transform.sin_theta = 1.0f;
        foc->transform.cos_theta = 0.0f;
        foc->transform.Vd        = foc->align_voltage;
        foc->transform.Vq        = 0.0f;
        foc->align_counter++;

        /* At the end of Phase 2: compute and validate the offset. */
        if (foc->align_counter == (2u * phase_ticks)) {

            foc->angle_sensor.offset2_rad = foc->angle_sensor.mech_angle_rad;

            float m1 = foc->angle_sensor.offset1_rad;
            float m2 = foc->angle_sensor.offset2_rad;

            /* Expected mechanical displacement for a 90° electrical step. */
            float expected_mech_delta = (FOC_PI_F / 2.0f) / (float)foc->angle_sensor.pole_pairs;

            /* Actual mechanical displacement, unwrapped to [−π, π). */
            float actual_delta = m2 - m1;
            while (actual_delta >  FOC_PI_F) actual_delta -= FOC_TWO_PI;
            while (actual_delta < -FOC_PI_F) actual_delta += FOC_TWO_PI;

            /* Fault detection: ±0.2 rad (~11°) mechanical tolerance. */
            float error_forward = fabsf(actual_delta - expected_mech_delta);
            float error_reverse = fabsf(actual_delta + expected_mech_delta);

            if (error_reverse < 0.2f) {
                /* Rotor moved in the wrong direction — phase wiring reversed? */
                foc->fault_code |= FOC_FAULT_ALIGN_REVERSE;
                foc->state = FOC_STATE_FAULT;
                TIM1->BDTR &= ~TIM_BDTR_MOE_Msk;
                return;
            }
            else if (error_forward > 0.2f) {
                /* Rotor did not move far enough — too much friction or voltage too low? */
                foc->fault_code |= FOC_FAULT_ALIGN_FAILED;
                foc->state = FOC_STATE_FAULT;
                TIM1->BDTR &= ~TIM_BDTR_MOE_Msk;
                return;
            }

            /* Cogging correction: back-project offset2 by the expected delta,
             * then average with offset1 to cancel the cogging error component. */
            float m2_corrected = m2 - expected_mech_delta;
            while (m2_corrected < 0.0f) m2_corrected += FOC_TWO_PI;

            float diff = m2_corrected - m1;
            while (diff >  FOC_PI_F) diff -= FOC_TWO_PI;
            while (diff < -FOC_PI_F) diff += FOC_TWO_PI;

            foc->angle_sensor.angle_offset_rad = m1 + (diff * 0.5f);

            /* Wrap the computed offset into [0, 2π). */
            if (foc->angle_sensor.angle_offset_rad <  0.0f)      foc->angle_sensor.angle_offset_rad += FOC_TWO_PI;
            if (foc->angle_sensor.angle_offset_rad >= FOC_TWO_PI) foc->angle_sensor.angle_offset_rad -= FOC_TWO_PI;

            /* Reset speed estimator state — do not inherit stale angle differences. */
            foc->speed_loop.prev_elec_angle_rad       = foc->angle_sensor.elec_angle_rad;
            foc->speed_loop.angle_accumulator         = 0.0f;
            foc->speed_loop.accumulator_count         = 0;
            foc->speed_loop.elec_speed_filtered_rad_s = 0.0f;
            foc->speed_loop.mech_speed_rad_s          = 0.0f;
            foc->speed_loop.mech_speed_rpm            = 0.0f;
            foc->speed_loop.mech_speed_filtered_rpm   = 0.0f;

            foc->align_counter++;
            foc->state = FOC_STATE_CLOSED_LOOP;
        }
    }
}


/*
 * ADC CALIBRATION
 */

/**
 * @brief Accumulate zero-current ADC readings to compute the shunt offset.
 *
 * Called every ISR cycle during FOC_STATE_ADC_CALIB. PWM outputs are at 50 %
 * duty (set by HAL before this state is entered), so the net average current
 * through each shunt is zero. Raw ADC counts from JDR1 and JDR2 are summed
 * over FOC_ADC_CALIB_SAMPLES cycles, then divided to form the mean offset.
 *
 * If either offset falls outside [ADC_OFFSET_MIN, ADC_OFFSET_MAX] the
 * hardware is deemed faulty and FOC_STATE_FAULT is set. Otherwise the
 * controller transitions to FOC_STATE_ALIGNMENT.
 *
 * @param foc  Pointer to the FOC state object.
 */
void FOC_ADC_Calibration(FOC_State_t *foc)
{
    /* Accumulate raw injected ADC counts (offset_a/b start at 0 after memset). */
    foc->current_sensor.adc_raw_a = (uint16_t)(ADC1->JDR1);
    foc->current_sensor.adc_raw_b = (uint16_t)(ADC1->JDR2);

    foc->current_sensor.offset_a += (float)foc->current_sensor.adc_raw_a;
    foc->current_sensor.offset_b += (float)foc->current_sensor.adc_raw_b;
    foc->current_sensor.calibration_count++;

    if (foc->current_sensor.calibration_count >= FOC_ADC_CALIB_SAMPLES) {

        /* Compute the mean zero-current ADC count. */
        foc->current_sensor.offset_a /= (float)FOC_ADC_CALIB_SAMPLES;
        foc->current_sensor.offset_b /= (float)FOC_ADC_CALIB_SAMPLES;
        foc->current_sensor.calibration_count = 0u;

        /* Sanity check: reject offsets outside the expected window around 1.5 V.
         * A value outside [ADC_OFFSET_MIN, ADC_OFFSET_MAX] indicates a hardware fault
         * (open shunt, broken op-amp bias, incorrect VREF, etc.).              */
        if (foc->current_sensor.offset_a < ADC_OFFSET_MIN ||
            foc->current_sensor.offset_a > ADC_OFFSET_MAX ||
            foc->current_sensor.offset_b < ADC_OFFSET_MIN ||
            foc->current_sensor.offset_b > ADC_OFFSET_MAX) {

            TIM1->BDTR &= ~TIM_BDTR_MOE_Msk;
            foc->fault_code |= (uint32_t)FOC_FAULT_CALIB_FAILED;
            foc->state = FOC_STATE_FAULT;
        } else {
            foc->state = FOC_STATE_ALIGNMENT;
        }
    }
}


/*
 * PI CONTROLLERS
 */

/**
 * @brief Execute the d-axis and q-axis PI current controllers.
 *
 * Both controllers use conditional anti-windup: the integrator is only
 * updated when the output candidate is not saturated in the error direction.
 * This prevents integrator wind-up during voltage saturation while still
 * allowing the integrator to charge when coming off a limit.
 *
 * Writes transform.Vd and transform.Vq.
 *
 * @param foc  Pointer to the FOC state object.
 */
void FOC_PI_Controller(FOC_State_t *foc)
{
    PI_Controller_t *p;

    /* ── D-axis (flux) PI controller ── */
    p           = &foc->pi_id;
    p->setpoint = foc->speed_loop.Id_ref; /* Target flux — typically 0 A for MTPA */
    p->feedback = foc->transform.Id;
    p->error    = p->setpoint - p->feedback;

    float id_int_candidate = p->integral + p->Ki * p->error * foc->Ts;
    float vd_candidate     = p->Kp * p->error + id_int_candidate;

    /* Conditional anti-windup: freeze integrator if saturated in the error direction. */
    uint8_t id_upper_sat = (vd_candidate > p->out_max) && (p->error > 0.0f);
    uint8_t id_lower_sat = (vd_candidate < p->out_min) && (p->error < 0.0f);
    if (!id_upper_sat && !id_lower_sat) {
        p->integral = id_int_candidate;
    }
    p->output         = fclamp(p->Kp * p->error + p->integral, p->out_min, p->out_max);
    foc->transform.Vd = p->output;

    /* ── Q-axis (torque) PI controller ── */
    p           = &foc->pi_iq;
    p->setpoint = foc->speed_loop.Iq_ref; /* Torque demand from the speed loop */
    p->feedback = foc->transform.Iq;
    p->error    = p->setpoint - p->feedback;

    float iq_int_candidate = p->integral + p->Ki * p->error * foc->Ts;
    float vq_candidate     = p->Kp * p->error + iq_int_candidate;

    uint8_t iq_upper_sat = (vq_candidate > p->out_max) && (p->error > 0.0f);
    uint8_t iq_lower_sat = (vq_candidate < p->out_min) && (p->error < 0.0f);
    if (!iq_upper_sat && !iq_lower_sat) {
        p->integral = iq_int_candidate;
    }
    p->output         = fclamp(p->Kp * p->error + p->integral, p->out_min, p->out_max);
    foc->transform.Vq = p->output;
}

/**
 * @brief Execute the outer speed PI controller.
 *
 * Applied only in FOC_STATE_CLOSED_LOOP; returns immediately with zeroed
 * outputs in all other states to prevent stale integrals from causing a
 * torque spike on re-entry.
 *
 * Features:
 *   - Uni-directional drive: out_min is clamped to 0.0 A (no active braking).
 *   - First-order setpoint ramp (α = 0.02) to prevent sudden torque steps.
 *   - Conditional anti-windup with integrator hard-clamping when saturated.
 *
 * @param foc  Pointer to the FOC state object.
 */
void FOC_Speed_PI_Controller(FOC_State_t *foc)
{
    PI_Controller_t *p  = &foc->pi_speed;
    SpeedLoop_t     *sl = &foc->speed_loop;

    /* Safety: run only in closed-loop mode. */
    if (foc->state != FOC_STATE_CLOSED_LOOP) {
        p->integral  = 0.0f;
        p->setpoint  = 0.0f;
        sl->Iq_ref   = 0.0f;
        return;
    }

    /* Uni-directional: engage throttle only, no active braking. */
    p->out_min = 0.0f;

    /* First-order setpoint ramp — prevents instantaneous torque steps. */
    p->setpoint = (0.02f * sl->target_speed_rpm) + (0.98f * p->setpoint);

    p->feedback = sl->mech_speed_filtered_rpm;
    p->error    = p->setpoint - p->feedback;

    /* dt for this controller equals Ts × downsample_ratio. */
    float dt = foc->Ts * (float)sl->downsample_ratio;

    float speed_int_candidate = p->integral + (p->Ki * p->error * dt);
    float iq_ref_candidate    = (p->Kp * p->error) + speed_int_candidate;

    /* Conditional anti-windup with integrator hard-clamping. */
    uint8_t speed_upper_sat = (iq_ref_candidate > p->out_max) && (p->error > 0.0f);
    uint8_t speed_lower_sat = (iq_ref_candidate < p->out_min) && (p->error < 0.0f);

    if (!speed_upper_sat && !speed_lower_sat) {
        p->integral = speed_int_candidate;
    } else {
        if (p->integral > p->out_max) p->integral = p->out_max;
        if (p->integral < p->out_min) p->integral = p->out_min;
    }

    /* Compute final output and clamp. */
    p->output = (p->Kp * p->error) + p->integral;
    if (p->output > p->out_max) p->output = p->out_max;
    if (p->output < p->out_min) p->output = p->out_min;

    sl->Iq_ref = p->output;
}


/*
 * MAIN ISR ROUTINE
 */

/**
 * @brief Main FOC routine — call once per PWM period from the injected ADC callback.
 *
 * Execution order:
 *   1. Record profiler start timestamp.
 *   2. Trigger SPI angle read (bare-metal, CS low + DR write).
 *   3. Read phase currents from JDR1/JDR2 while SPI transfer is in progress.
 *   4. Collect SPI result and run angle mathematics.
 *   5. Update speed estimator.
 *   6. Dispatch to the active state handler (Calib / Align / Open / Closed / Fault).
 *   7. Compute CORDIC sin/cos for the active angle (skipped in ALIGNMENT).
 *   8. Clarke + Park transform.
 *   9. PI current controllers (CLOSED_LOOP only).
 *  10. Inverse Park + SVPWM.
 *  11. Write CCR registers.
 *
 * @param foc  Pointer to the FOC state object.
 */
void FOC_Routine(FOC_State_t *foc)
{
    foc->profiler.t_start = DWT->CYCCNT;

    /* 1. Trigger SPI angle read — hardware clock starts immediately. */
    FOC_Trigger_Angle(foc);
    foc->profiler.t_spi_trig = DWT->CYCCNT;

    /* 2. Read phase currents while SPI transfer completes in parallel. */
    FOC_Read_Currents(foc);
    foc->profiler.t_adc_read = DWT->CYCCNT;

    /* 3. Collect SPI result and compute angle. */
    FOC_Update_Angle(foc);
    foc->profiler.t_spi_read = DWT->CYCCNT;

    /* 4. Update speed estimator (runs PI controller at end of downsample window). */
    FOC_Calculate_Speed(foc);
    foc->profiler.t_extrapol = DWT->CYCCNT;

    /* 5. Clear voltage demands unless alignment is setting them directly. */
    if (foc->state != FOC_STATE_ALIGNMENT) {
        foc->transform.Vd               = 0.0f;
        foc->transform.Vq               = 0.0f;
        foc->angle_sensor.active_angle  = 0.0f;
    }

    /* 6. State machine dispatch. */
    switch (foc->state) {
        case FOC_STATE_INIT:
        default:
            break;

        case FOC_STATE_ADC_CALIB:
            FOC_ADC_Calibration(foc);
            break;

        case FOC_STATE_ALIGNMENT:
            FOC_Align_Sensor(foc);
            break;

        case FOC_STATE_OPEN_LOOP:
            FOC_Open_Loop_Test(foc, foc->open_loop_voltage, foc->open_loop_speed_hz);
            foc->angle_sensor.active_angle = foc->open_loop_angle_rad;
            break;

        case FOC_STATE_CLOSED_LOOP:
            /* Use the encoder angle — the PI controllers run below. */
            foc->angle_sensor.active_angle = foc->angle_sensor.elec_angle_rad;
            break;

        case FOC_STATE_FAULT:
            /* Disable gate drivers and abort — do not touch the PWM pipeline. */
            TIM1->BDTR &= ~TIM_BDTR_MOE_Msk;
            return;
    }

    /* 7. CORDIC sin/cos — skipped in ALIGNMENT (sin/cos set directly by FOC_Align_Sensor). */
    if (foc->state != FOC_STATE_ALIGNMENT) {
        FOC_Calculate_SinCos_CORDIC(foc, foc->angle_sensor.active_angle);
    }

    /* 8. Clarke + Park transform. */
    FOC_Clarke_Park(foc);
    foc->profiler.t_clarke_park = DWT->CYCCNT;

    /* 9. PI current controllers — closed loop only, runs after Park. */
    if (foc->state == FOC_STATE_CLOSED_LOOP) {
        FOC_PI_Controller(foc);
    }
    foc->profiler.t_pi = DWT->CYCCNT;

    /* 10. Inverse Park + SVPWM. */
    FOC_Inverse_Park(foc);
    FOC_SVPWM(foc);
    foc->profiler.t_svpwm = DWT->CYCCNT;

    /* 11. Write duty cycles to TIM1 compare registers. */
    FOC_Update_PWM(foc);
    foc->profiler.t_ccr = DWT->CYCCNT;
}
