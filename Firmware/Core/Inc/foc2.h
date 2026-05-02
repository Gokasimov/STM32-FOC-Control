/*
 * foc2.h
 *
 * Created on: Apr 14, 2026
 * Author: fgok5
 *
 * @brief — Field-Oriented Control Type Definitions and API
 *
 * All FOC data structures and public function prototypes are declared here.
 * Include this file in any translation unit that drives or monitors the FOC
 * controller. foc2.c contains the implementations.
 */

#ifndef INC_FOC2A_H_
#define INC_FOC2A_H_

#include <stdint.h>
#include <math.h>
#include <config2.h>
#define ARM_MATH_CM4
#include "arm_math.h"



/*
 * STATE MACHINE
 */

/**
 * @brief Top-level FOC operating states.
 *
 *  INIT        – Hardware peripherals being configured; not safe to run.
 *
 *  ADC_CALIB   – PWM outputs held at 50 % duty (defined, zero-average-current
 *                state). ADC results are accumulated over FOC_ADC_CALIB_SAMPLES
 *                cycles and averaged to determine the true zero-current offset
 *                for each shunt channel. Transitions automatically to ALIGNMENT.
 *
 *  ALIGNMENT   – Rotor is driven to a known electrical angle (D-axis lock) to
 *                calibrate the encoder zero offset. Two-point measurement is
 *                used to detect reversed wiring and reject cogging error.
 *
 *  OPEN_LOOP   – Voltage-mode V/f ramp; no current feedback.
 *                Used for initial motor characterisation tests.
 *
 *  CLOSED_LOOP – Full FOC: encoder-based Park/Clarke + dual PI current control
 *                + optional outer speed loop.
 *
 *  FAULT       – Any unrecoverable error (over-current, encoder loss, etc.).
 *                All PWM outputs disabled; fault_code holds the reason.
 */

typedef enum
{
    FOC_STATE_INIT         = 0,
    FOC_STATE_ADC_CALIB    = 1,
    FOC_STATE_ALIGNMENT    = 2,
    FOC_STATE_OPEN_LOOP    = 3,
    FOC_STATE_CLOSED_LOOP  = 4,
    FOC_STATE_FAULT        = 5
} FOC_RunState_t;



/*
 * FAULT CODES
 */

/**
 * @brief Fault code bit-field.
 *
 * Bits may be OR-ed together if multiple faults are latched simultaneously.
 * Clear the fault_code field and transition back to INIT to attempt recovery.
 */
typedef enum
{
    FOC_FAULT_NONE            = 0x00u,
    FOC_FAULT_OVERCURRENT     = 0x01u, /**< |Ia| or |Ib| exceeded the current limit            */
    FOC_FAULT_OVERVOLTAGE     = 0x02u, /**< Bus voltage above threshold                        */
    FOC_FAULT_UNDERVOLTAGE    = 0x04u, /**< Bus voltage below threshold                        */
    FOC_FAULT_ENCODER_LOSS    = 0x08u, /**< SPI read error or stale angle data                 */
    FOC_FAULT_OVERTEMPERATURE = 0x10u, /**< Reserved for future NTC temperature sensing        */
    FOC_FAULT_INIT_FAILED     = 0x20u, /**< Peripheral initialisation did not complete         */
    FOC_FAULT_CALIB_FAILED    = 0x40u, /**< Calibrated ADC offset outside the safe band        */
    FOC_FAULT_ALIGN_REVERSE   = 0x60u, /**< Rotor moved opposite to the commanded direction    */
    FOC_FAULT_ALIGN_FAILED    = 0x80u  /**< Rotor did not reach the expected alignment position */
} FOC_FaultCode_t;

/*
 * LOG MODE
 */

/**
 * @brief Selects which set of signals the background logger captures.
 *
 * Set foc.log_mode before calling LOG2A_Trigger().  Each mode maps to
 * one test-scenario wrapper in log2.c and one Python analysis script.
 */
typedef enum
{
    LOG_MODE_DISABLED    = 0,  /**< No logging                         */
    LOG_MODE_ADC_NOISE   = 1,  /**< Raw ADC counts → adc_test.py       */
    LOG_MODE_ENCODER     = 2,  /**< Encoder angles → encoder_test.py   */
    LOG_MODE_OPEN_LOOP   = 3,  /**< Open-loop FOC → open_loop_test.py  */
    LOG_MODE_ALIGNMENT   = 4,  /**< Alignment data → alignment_test.py */
    LOG_MODE_CLOSED_LOOP = 5,  /**< Closed-loop PI → grafik.py         */
    LOG_MODE_DWT_PROFILE = 6   /**< ISR timing → dwt_profiling.py      */
} FOC_LogMode_t;



/*
 * ANGLE SENSOR (AS5047D)
 */

/**
 * @brief All variables associated with the AS5047D magnetic encoder.
 *
 * The AS5047D outputs a 14-bit absolute angle per SPI transaction.
 * Electrical angle is derived as:
 *     elec_angle_rad = fmodf(mech_angle_rad * pole_pairs, TWO_PI)
 *
 * A first-order predictor compensates for the SPI + calculation pipeline delay:
 *     predicted_angle = elec_raw + elec_speed_filtered_rad_s * system_delay_s
 */

typedef struct
{
    /* --- Angle values --- */
    float    mech_angle_rad;              /**< Mechanical shaft angle [rad]                    */
    float    elec_angle_rad;              /**< Electrical angle used by Clarke/Park [rad]      */
    float    angle_offset_rad;           /**< Encoder zero offset captured during alignment    */

    /* --- Delay compensation --- */
    float    elec_raw;            /**< Electrical angle before delay compensation [rad]        */
    float    system_delay_s;      /**< Pipeline delay to compensate (live-tunable) [s]         */
    float    predicted_angle;     /**< elec_raw + speed × system_delay_s (unwrapped) [rad]    */
    float    active_angle;        /**< Angle actually fed into Clarke/Park this cycle [rad]    */

    /* --- Two-point alignment intermediate values --- */
    float    offset1_rad;         /**< Mechanical angle recorded at electrical 0° lock [rad]  */
    float    offset2_rad;         /**< Mechanical angle recorded at electrical 90° lock [rad] */

    /* --- Raw SPI data --- */
    uint16_t raw_angle;           /**< 14-bit raw encoder count [0 … 16383]                   */

    /* --- Configuration and status --- */
    uint8_t  pole_pairs;          /**< Motor pole pair count (from config2.h)                  */
    uint8_t  spi_error_flag;      /**< 1 = AS5047D reported an error in the last frame        */
} AngleSensor_t;




/*
 * CURRENT SENSOR (Low-Side Shunt + TLV9062)
 */

/**
 * @brief All variables associated with shunt + op-amp current sensing.
 *
 * Phase C is always reconstructed from Kirchhoff's current law:
 *     Ic = -(Ia + Ib)
 *
 * The ADC operates in injected mode, triggered by TIM1 TRGO2 at the PWM
 * valley (CCR5 = ARR − 5) to sample currents at the centre of the PWM period.
 *
 * Conversion formula:
 *     V_sense = (adc_raw / ADC_RES) × VREF − V_offset
 *     I_phase = V_sense / (Gain × Rshunt)
 */
typedef struct
{
    /* --- Raw hardware values --- */
    uint16_t adc_raw_a;              /**< Injected ADC result for phase A             */
    uint16_t adc_raw_b;              /**< Injected ADC result for phase B             */

    /* --- Zero-current calibration offsets (filled during ADC_CALIB state) --- */
    float    offset_a;               /**< Zero-current ADC count for channel A        */
    float    offset_b;               /**< Zero-current ADC count for channel B        */
    uint32_t calibration_count;      /**< Sample accumulation counter during CALIB    */

    /* --- Physical currents --- */
    float    Ia;                     /**< Phase A current [A]                         */
    float    Ib;                     /**< Phase B current [A]                         */
    float    Ic;                     /**< Phase C current [A] (reconstructed)         */

    /* --- Pre-computed conversion factor --- */
    float    adc_to_amps;            /**< Multiply (raw − offset) by this to get [A] */

    /* --- Protection threshold --- */
    float    overcurrent_limit_a;    /**< Fault threshold [A], e.g. 30 A             */
} CurrentSensor_t;


/*
 * PI CONTROLLER
 */

/**
 * @brief Discrete-time PI controller with symmetric output clamping
 *        and conditional anti-windup.
 *
 * Update equation (forward Euler, per ISR cycle):
 *     error        = setpoint − feedback
 *     int_candidate = integral + Ki × error × Ts
 *     out_candidate = Kp × error + int_candidate
 *     if NOT saturated in the direction of the error:
 *         integral = int_candidate      ← conditional anti-windup
 *     output = clamp(Kp × error + integral, out_min, out_max)
 */
typedef struct
{
    /* --- Tuning parameters --- */
    float Kp;       /**< Proportional gain                                    */
    float Ki;       /**< Integral gain (pre-scaled; multiply by Ts in update) */

    /* --- Output saturation limits --- */
    float out_min;  /**< Lower output clamp (same units as output)            */
    float out_max;  /**< Upper output clamp                                   */

    /* --- Runtime state --- */
    float setpoint; /**< Desired value (written by speed loop or user)        */
    float feedback; /**< Measured value (written before each controller call) */
    float error;    /**< setpoint − feedback (computed internally)            */
    float integral; /**< Accumulated integral term                            */
    float output;   /**< Controller output after saturation clamping          */
} PI_Controller_t;


/* =========================================================
 * COORDINATE TRANSFORMS (Clarke / Park / SVPWM)
 * ========================================================= */

/**
 * @brief Intermediate vectors for Clarke, Park, Inverse Park, and SVPWM.
 *
 * Data flow each ISR cycle:
 *   (Ia, Ib, Ic) → Clarke → (I_alpha, I_beta)
 *               → Park   → (Id, Iq)
 *               → PI_d/q → (Vd, Vq)
 *               → InvPark → (V_alpha, V_beta)
 *               → SVPWM  → (duty_a, duty_b, duty_c)
 */
typedef struct
{
    /* --- Clarke outputs (stationary αβ frame) --- */
    float I_alpha;      /**< α-axis stator current [A]              */
    float I_beta;       /**< β-axis stator current [A]              */

    /* --- Park outputs (rotating dq frame) --- */
    float Id;           /**< d-axis (flux) current [A]              */
    float Iq;           /**< q-axis (torque) current [A]            */

    /* --- PI controller voltage demands --- */
    float Vd;           /**< d-axis voltage demand [V]              */
    float Vq;           /**< q-axis voltage demand [V]              */

    /* --- Inverse Park outputs (αβ voltage vectors) --- */
    float V_alpha;      /**< α-axis voltage [V]                     */
    float V_beta;       /**< β-axis voltage [V]                     */

    /* --- Pre-computed trig values (updated by CORDIC each cycle) --- */
    float sin_theta;    /**< sin(elec_angle_rad)                    */
    float cos_theta;    /**< cos(elec_angle_rad)                    */
} Transform_t;




/*
 * SPEED LOOP
 */

/**
 * @brief Variables for the outer speed estimation and control loop.
 *
 * Speed is estimated from consecutive electrical angle differences:
 *     Δθ_elec = elec_angle_rad[n] − elec_angle_rad[n−1]  (unwrapped)
 *     ω_elec  = Δθ_elec / Ts_accumulated   [rad/s]
 *     ω_mech  = ω_elec / pole_pairs
 *     RPM     = ω_mech × (60 / 2π)
 *
 * An angle accumulator downsamples the noisy per-ISR delta before the
 * IIR low-pass filter is applied, improving the SNR of the estimate.
 */
typedef struct
{
    /* --- Speed setpoints --- */
    float    target_speed_rpm;              /**< User-commanded shaft speed [RPM]          */
    float    target_speed_rad_s;            /**< Derived from target_speed_rpm [rad/s]     */

    /* --- Measured speed --- */
    float    mech_speed_rpm;                /**< Unfiltered speed estimate [RPM]           */
    float    mech_speed_rad_s;              /**< Unfiltered speed estimate [rad/s]         */
    float    mech_speed_filtered_rpm;       /**< IIR low-pass filtered speed [RPM]         */

    /* --- Angle estimator state --- */
    float    prev_elec_angle_rad;           /**< Electrical angle at the previous ISR cycle*/
    float    speed_filter_coeff;            /**< IIR coefficient α ∈ (0,1); higher = smoother */
    float    elec_speed_filtered_rad_s;     /**< Filtered electrical speed [rad/s]         */

    /* --- Output to inner current loop --- */
    float    Iq_ref;                        /**< q-axis current reference from speed PI [A]*/
    float    Id_ref;                        /**< d-axis current reference (0 for MTPA) [A] */

    /* --- Speed limits and ramp --- */
    float      max_speed_rpm;              /**< Upper speed limit (spike rejection) [RPM] */
    float      ramp_rate_rpm_per_s;        /**< Acceleration ramp rate [RPM/s]            */

    /* --- Angle accumulator for downsampled speed estimation --- */
    float      angle_accumulator;          /**< Summed Δθ_elec over downsample window     */
    uint16_t   accumulator_count;          /**< Number of ISR cycles accumulated          */
    uint16_t   downsample_ratio;           /**< ISR cycles per speed update (e.g. 400)    */

} SpeedLoop_t;

/*
 * SVPWM WORKING VARIABLES
 */

/**
 * @brief Intermediate and output values for the Space Vector PWM block.
 *
 * Filled by FOC_SVPWM() and consumed by FOC_Update_PWM() each ISR cycle.
 */
typedef struct
{
    /* --- Saturation check --- */
    float v_sq_sum;     /**< V_alpha² + V_beta² (magnitude squared)            */
    float v_mag;        /**< Voltage vector magnitude (CMSIS-DSP sqrt result)   */
    float v_max_lin;    /**< Linear modulation limit = Vbus / √3               */
    float scale;        /**< Saturation scale factor (< 1 when over-modulated)  */

    /* --- Inverse Clarke intermediates --- */
    float Va;           /**< Phase A reference voltage relative to DC midpoint  */
    float Vb;           /**< Phase B reference voltage                          */
    float Vc;           /**< Phase C reference voltage                          */

    /* --- Zero-sequence injection (min-max saddle) --- */
    float v_min;        /**< Minimum of {Va, Vb, Vc}                           */
    float v_max;        /**< Maximum of {Va, Vb, Vc}                           */
    float v_offset;     /**< Zero-sequence component: −(v_min + v_max) / 2     */

    /* --- Pre-computed reciprocal (avoids run-time division) --- */
    float inv_vbus;     /**< 1.0f / Vbus                                        */

    /* --- Outputs --- */
    float mod_index;    /**< Modulation index (|V_ref| / v_max_lin)            */
    float duty_a;       /**< Phase A normalised duty cycle [0.0 … 1.0]         */
    float duty_b;       /**< Phase B normalised duty cycle [0.0 … 1.0]         */
    float duty_c;       /**< Phase C normalised duty cycle [0.0 … 1.0]         */
} SVPWM_t;

/*
 * DWT PROFILER
 */

/**
 * @brief DWT cycle-counter timestamps for each FOC pipeline stage.
 *
 * Each field is captured immediately after the corresponding stage completes.
 * Subtract consecutive timestamps to measure stage duration in CPU cycles.
 */
typedef struct
{
    uint32_t t_start;       /**< Start of ISR — pipeline entry point           */
    uint32_t t_spi_trig;    /**< After bare-metal SPI trigger (CS low + DR write)*/
    uint32_t t_adc_read;    /**< After ADC JDR1/JDR2 read + current conversion */
    uint32_t t_spi_read;    /**< After SPI RXNE polling + angle mathematics    */
    uint32_t t_extrapol;    /**< Reserved — angle extrapolation stage           */
    uint32_t t_clarke_park; /**< After CORDIC sin/cos + Clarke + Park          */
    uint32_t t_pi;          /**< After d-axis and q-axis PI controllers        */
    uint32_t t_svpwm;       /**< After Inverse Park + SVPWM                   */
    uint32_t t_ccr;         /**< After TIM1 CCR1/2/3 register write            */
    uint32_t t_log;         /**< After logger write (when profiling is active)  */
} FOC_Profiler_t;


/*
 * TOP-LEVEL FOC STATE OBJECT
 */

/**
 * @brief Top-level FOC controller object.
 *
 * A single instance of this struct holds the complete runtime state of
 * the FOC controller. Pass a pointer to every FOC function.
 *
 * Struct members are ordered largest-to-smallest alignment requirement
 * to minimise implicit padding on a 32-bit Cortex-M4.
 */
typedef struct
{
    /* --- Sub-objects (see sections above) --- */
    AngleSensor_t   angle_sensor;    /**< AS5047D encoder data                   */
    CurrentSensor_t current_sensor;  /**< Shunt + TLV9062 current measurements   */

    PI_Controller_t pi_id;           /**< d-axis current PI controller           */
    PI_Controller_t pi_iq;           /**< q-axis current PI controller           */
    PI_Controller_t pi_speed;        /**< Outer speed PI controller              */

    Transform_t     transform;       /**< Clarke/Park/SVPWM working variables    */
    SpeedLoop_t     speed_loop;      /**< Speed estimation and ramp              */
    SVPWM_t         svpwm;           /**< SVPWM modulation working variables     */
    FOC_Profiler_t  profiler;        /**< DWT cycle-counter timestamps           */

    /* --- Bus voltage tracking --- */
    float           v_pin;           /**< Raw pin voltage before divider [V]     */
    float           current_vbus;    /**< Instantaneous bus voltage reading [V]  */
    float           v_lim;           /**< PI output clamp = Vbus / √3 [V]       */

    /* --- Global drive parameters (set once during FOC_Init) --- */
    float           bus_voltage;     /**< DC-link voltage, IIR filtered [V]      */
    float           pwm_freq_hz;     /**< PWM switching frequency [Hz]           */
    float           Ts;              /**< ISR period = 1 / pwm_freq_hz [s]       */
    float           inv_vbus;        /**< Pre-computed 1.0f / bus_voltage        */
    uint32_t        arr_val;         /**< TIM1 ARR value (1875 at 40 kHz)        */

    /* --- ISR downsampling (for speed loop or other low-rate tasks) --- */
    uint8_t         downsample_ratio;   /**< Run every N interrupts (e.g. 4)    */
    uint8_t         downsample_counter; /**< Current interrupt counter           */

    /* --- Open-loop test state (used by FOC_Open_Loop_Test) --- */
    float           open_loop_angle_rad;  /**< Accumulating electrical angle [rad]  */
    float           open_loop_voltage;    /**< Target phase voltage amplitude [V]   */
    float           open_loop_speed_hz;   /**< Electrical frequency setpoint [Hz]   */

    /* --- State machine --- */
    volatile FOC_RunState_t state;        /**< Current operating state               */
    uint32_t        fault_code;           /**< Latched FOC_FaultCode_t bitmask       */
    FOC_LogMode_t   log_mode;             /**< Selects which signals are logged       */
    volatile uint16_t trigger_log;        /**< Set to 1 by main loop to arm logger   */

    /* --- Alignment --- */
    uint32_t        align_counter;   /**< ISR tick counter during rotor lock       */
    uint32_t        align_ticks;     /**< Total ticks to hold alignment (both phases)*/
    float           align_voltage;   /**< d-axis lock voltage [V]                  */

} FOC_State_t;

/*
 * PUBLIC API — Initialization
 */

/**
 * @brief Initialise the FOC_State_t object with hardware parameters.
 *
 * Must be called once after all peripheral initialisation (TIM1, SPI, ADC)
 * is complete and before any other FOC function.
 *
 * @param foc       Pointer to the FOC state object.
 * @param arr_val   TIM1 ARR value used to compute normalised duty cycles.
 * @param pwm_freq  PWM / ISR execution frequency [Hz].
 */
void FOC_Init(FOC_State_t *foc, uint32_t arr_val, float pwm_freq);


/*
 * PUBLIC API — Main routine
 */

/**
 * @brief Main FOC ISR routine — execute once per PWM period from the injected ADC callback.
 *
 * Dispatches to the correct sub-routine based on foc->state:
 *
 *   FOC_STATE_INIT        → no-op
 *   FOC_STATE_ADC_CALIB   → FOC_ADC_Calibration()
 *   FOC_STATE_ALIGNMENT   → FOC_Align_Sensor()
 *   FOC_STATE_OPEN_LOOP   → FOC_Open_Loop_Test()
 *   FOC_STATE_CLOSED_LOOP → FOC_Read_Currents() → FOC_Trigger_Angle() →
 *                           FOC_Update_Angle() → FOC_Calculate_Speed() →
 *                           FOC_Clarke_Park() → FOC_PI_Controller() →
 *                           FOC_Inverse_Park() → FOC_SVPWM() → FOC_Update_PWM()
 *   FOC_STATE_FAULT       → disable PWM outputs, return immediately
 *
 * @param foc  Pointer to the FOC state object.
 */
void FOC_Routine(FOC_State_t *foc);


/*
 * PUBLIC API — Test and Calibration
 */

/**
 * @brief Open-loop sinusoidal voltage injection for hardware validation.
 *
 * Applies a rotating voltage vector of magnitude @p target_voltage at electrical
 * frequency @p speed_hz. No current or position feedback is used. Intended to
 * verify phase wiring, gate driver, and power-stage operation before closing
 * the control loop.
 *
 * Call from the TIM1 update ISR at the PWM rate.
 *
 * @param foc            Pointer to the FOC state object.
 * @param target_voltage Peak phase voltage amplitude [V].
 * @param speed_hz       Desired electrical rotation frequency [Hz].
 */
void FOC_Open_Loop_Test(FOC_State_t *foc, float target_voltage, float speed_hz);

/**
 * @brief Two-point rotor alignment to capture the encoder zero offset.
 *
 * Phase 1: forces Vd = align_voltage, Vq = 0, θ_elec = 0° for align_ticks/2 cycles.
 * Phase 2: forces Vd = align_voltage, Vq = 0, θ_elec = 90° for align_ticks/2 cycles.
 * On completion, computes angle_offset_rad from the two encoder readings and
 * transitions to FOC_STATE_CLOSED_LOOP. Sets FOC_STATE_FAULT if the rotor
 * moved in the wrong direction or did not move far enough.
 *
 * Call from the TIM1 update ISR at the PWM rate.
 *
 * @param foc  Pointer to the FOC state object.
 */
void FOC_Align_Sensor(FOC_State_t *foc);

/**
 * @brief Run the ADC zero-current calibration routine.
 *
 * Accumulates raw ADC counts from JDR1/JDR2 over FOC_ADC_CALIB_SAMPLES cycles,
 * then stores the mean as offset_a and offset_b. Verifies that the offsets fall
 * within the expected window (ADC_OFFSET_MIN … ADC_OFFSET_MAX); sets
 * FOC_STATE_FAULT on failure, FOC_STATE_ALIGNMENT on success.
 *
 * @param foc  Pointer to the FOC state object.
 */
void FOC_ADC_Calibration(FOC_State_t *foc);


/* =========================================================
 * PUBLIC API — Math and Transforms
 * ========================================================= */

/**
 * @brief Space Vector PWM modulation.
 *
 * Converts (V_alpha, V_beta) into three normalised duty cycles
 * (svpwm.duty_a/b/c) using min-max zero-sequence injection.
 * This is mathematically equivalent to sector-based SVPWM with no
 * sector lookup table and no trigonometric functions.
 * Duty cycles are in [0.0, 1.0] and scaled for centre-aligned TIM1.
 *
 * @param foc  Pointer to the FOC state object.
 */
void FOC_SVPWM(FOC_State_t *foc);

/**
 * @brief Write the computed duty cycles to TIM1 compare registers.
 *
 * Converts normalised duty cycles (svpwm.duty_a/b/c) to integer CCR values
 * and writes them directly to TIM1_CCR1/CCR2/CCR3 (no HAL overhead).
 *
 * @param foc  Pointer to the FOC state object.
 */
void FOC_Update_PWM(FOC_State_t *foc);

/**
 * @brief Inverse Park transform: dq voltage → αβ voltage vectors.
 *
 *   V_alpha = Vd·cos(θ) − Vq·sin(θ)
 *   V_beta  = Vd·sin(θ) + Vq·cos(θ)
 *
 * Uses pre-computed sin_theta/cos_theta from the transform struct.
 *
 * @param foc  Pointer to the FOC state object.
 */
void FOC_Inverse_Park(FOC_State_t *foc);

/**
 * @brief Clarke + Park transforms: (Ia, Ib, Ic) → (Id, Iq).
 *
 * Clarke (amplitude-invariant):
 *   I_alpha = Ia
 *   I_beta  = (Ia + 2·Ib) / √3
 *
 * Park:
 *   Id =  I_alpha·cos(θ) + I_beta·sin(θ)
 *   Iq = −I_alpha·sin(θ) + I_beta·cos(θ)
 *
 * Reads pre-computed sin_theta/cos_theta set by FOC_Calculate_SinCos_CORDIC().
 *
 * @param foc  Pointer to the FOC state object.
 */
void FOC_Clarke_Park(FOC_State_t *foc);


/* =========================================================
 * PUBLIC API — Sensor and ADC
 * ========================================================= */

/**
 * @brief Assert CS low and send the ANGLECOM SPI command frame (bare-metal).
 *
 * Enables SPI1, drives CS low via BSRR, and writes the 16-bit command to
 * the SPI data register. The hardware clock starts immediately. FOC_Update_Angle()
 * must be called later to collect the result after the current conversion is done.
 * Cost: < 10 CPU cycles (versus ~700 cycles for HAL_SPI_Transmit).
 *
 * @param foc  Pointer to the FOC state object.
 */
void FOC_Trigger_Angle(FOC_State_t *foc);

/**
 * @brief Poll for SPI completion and update all angle fields (bare-metal).
 *
 * Waits for the RXNE flag, reads the 16-bit reply, releases CS, checks the
 * AS5047D error flag, and runs the angle and delay-compensation mathematics.
 * Because the ADC current read is executed between Trigger and Update, the
 * SPI transfer is almost complete by the time this function is called —
 * typical polling wait is < 150 cycles.
 *
 * @param foc  Pointer to the FOC state object.
 */
void FOC_Update_Angle(FOC_State_t *foc);

/**
 * @brief Read injected ADC results and convert to phase currents in Amperes.
 *
 * Reads JDR1/JDR2, subtracts the zero-current offset, and applies the
 * adc_to_amps scale factor. Reconstructs Ic = −(Ia + Ib). Triggers
 * FOC_STATE_FAULT if |Ia| or |Ib| exceeds overcurrent_limit_a.
 *
 * @param foc  Pointer to the FOC state object.
 */
void FOC_Read_Currents(FOC_State_t *foc);

/**
 * @brief Estimate shaft speed from consecutive electrical angle samples.
 *
 * Accumulates Δθ_elec over downsample_ratio ISR cycles, applies spike
 * rejection, clamps to max_speed_rpm, runs an IIR low-pass filter, and
 * updates mech_speed_filtered_rpm. Calls FOC_Speed_PI_Controller() when
 * the downsample window expires.
 *
 * @param foc  Pointer to the FOC state object.
 */
void FOC_Calculate_Speed(FOC_State_t *foc);

/**
 * @brief Update bus voltage from a raw ADC reading and recalculate PI limits.
 *
 * Converts the raw 12-bit ADC count through the resistor divider to obtain
 * the actual Vbus. Applies an IIR filter (α = 0.05) and primes the filter
 * to the instantaneous value if bus_voltage was previously zero. Sets
 * FOC_STATE_FAULT on over- or under-voltage. Updates inv_vbus, v_lim, and
 * the PI controller output clamps.
 *
 * @param foc       Pointer to the FOC state object.
 * @param vbus_raw  Raw 12-bit ADC reading from the voltage divider input.
 */
void FOC_Update_VBUS(FOC_State_t *foc, uint16_t vbus_raw);


/* =========================================================
 * PUBLIC API — Controllers
 * ========================================================= */

/**
 * @brief Execute the d-axis and q-axis PI current controllers.
 *
 * Runs pi_id (setpoint = speed_loop.Id_ref, typically 0 A for MTPA) and
 * pi_iq (setpoint = speed_loop.Iq_ref from the speed loop). Writes results
 * to transform.Vd and transform.Vq. Uses conditional anti-windup: the
 * integrator is frozen when the output is saturated in the error direction.
 *
 * @param foc  Pointer to the FOC state object.
 */
void FOC_PI_Controller(FOC_State_t *foc);

/**
 * @brief Execute the outer speed PI controller.
 *
 * Runs pi_speed with a first-order setpoint ramp (α = 0.02) applied to
 * target_speed_rpm. Feedback is mech_speed_filtered_rpm. Output is written
 * to speed_loop.Iq_ref. One-directional drive only: out_min is clamped to
 * 0.0 A (no active braking). The controller is reset and returns immediately
 * when not in FOC_STATE_CLOSED_LOOP.
 *
 * @param foc  Pointer to the FOC state object.
 */
void FOC_Speed_PI_Controller(FOC_State_t *foc);


#include "log2.h"

#endif /* INC_FOC2A_H_ */


