/*
 * config2.h
 *
 * Created on: Apr 14, 2026
 * Author: fgok5
 *
 * @brief - Central Parameter File
 *
 * All hardware constants are defined here. MISRA-C Rule 8.9.
 * Magic numbers must NOT appear in any other source file.
 */

#ifndef INC_CONFIG_H_
#define INC_CONFIG_H_

#include <stdint.h> /* uint8_t, uint16_t, uint32_t */

/*
 * MOTOR PARAMETERS — A2212 1000KV
 **/
#define FOC_MOTOR_R_OHM        (0.15F)         /**< Phase resistance [Ω]                    */
#define FOC_MOTOR_L_H          (0.00000308F)   /**< Phase inductance [H] = 3.08 µH          */
#define FOC_MOTOR_KV           (1000U)         /**< Motor KV rating [RPM/V]                 */
#define FOC_MOTOR_MAX_RPM      (12000U)        /**< Maximum mechanical speed [RPM]          */
#define FOC_MOTOR_POLE_PAIRS   (7U)            /**< Pole pair count for A2212 (14 magnets)  */

/*
 * CURRENT SENSING — Low-Side Shunt + TLV9062 Op-Amp
*/
#define FOC_SHUNT_R_OHM        (0.005F)        /**< Shunt resistor value [Ω] = 5 mΩ         */
#define FOC_OPAMP_GAIN         (12.0F)         /**< Op-amp gain                             */
#define FOC_OPAMP_OFFSET_V     (1.59F)         /**< Op-amp output bias voltage [V]          */
#define FOC_ADC_VREF_V         (3.3F)          /**< ADC reference voltage [V]               */
#define FOC_ADC_RESOLUTION     (4096.0F)       /**< 12-bit ADC step count (2^12)            */
#define VBUS_RESISTOR_DIVIDER  (25.3F / 3.3F) /**< Voltage divider ratio: 22kΩ top, 3.3kΩ bottom */

/**
 * @brief Current scale factor [A/LSB]
 *
 * Converts a raw ADC difference (raw − offset) into phase current:
 *     I [A] = (raw − offset) × I_SCALE
 *
 * Derivation:
 *     I_SCALE = Vref / (ADC_RES × Rshunt × Gain)
 *             = 3.3 / (4096 × 0.005 × 12) ≈ 0.013427734 A/LSB
 */
#define FOC_I_SCALE_A_PER_LSB  (FOC_ADC_VREF_V / (FOC_ADC_RESOLUTION * FOC_SHUNT_R_OHM * FOC_OPAMP_GAIN))

/*
 * PROTECTION LIMITS
 */
#define FOC_I_MAX_A            (30.0F)  /**< Maximum phase current — HARDWARE RULE [A]       */
#define FOC_OC_FAULT_CNT       (3U)     /**< Consecutive over-current events before latched fault */

/*
 * ADC CALIBRATION (ZERO-CURRENT OFFSET)
 */
#define FOC_ADC_CALIB_SAMPLES  (5000U)
#define ADC_OFFSET_MIN         (1800.0F) /**< Lower LSB tolerance for a 1.5 V op-amp bias circuit */
#define ADC_OFFSET_MAX         (2100.0F) /**< Upper LSB tolerance for a 1.5 V op-amp bias circuit */

/*
 * PI CONTROLLER — INITIAL GAINS
 */
#define FOC_PI_IQ_KP           (0.01F)   /**< Iq current PI proportional gain [initial]    */
#define FOC_PI_IQ_KI           (800.0F)  /**< Iq current PI integral gain [initial]        */
#define FOC_PI_ID_KP           (0.01F)   /**< Id current PI proportional gain [initial]    */
#define FOC_PI_ID_KI           (800.0F)  /**< Id current PI integral gain [initial]        */
#define FOC_PI_SPEED_KP        (0.0001F) /**< Speed PI proportional gain                   */
#define FOC_PI_SPEED_KI        (0.0002F) /**< Speed PI integral gain                       */

/*
 * LOGGER — RAM RING BUFFER
 */
#define LOG2A_BUFFER_SAMPLES   (512U)   /**< Number of samples in the ring buffer          */
#define LOG2A_CHANNEL_COUNT    (9U)     /**< Channels per sample: Ia,Ib,Id,Iq,Vd,Vq,θ,ω,cycles */

/*
 * AS5047D ENCODER PARAMETERS
 */
/** SPI command to read the ANGLECOM register (R=1, ADDR=0x3FFF, parity=1). */
#define AS5047D_CMD_READ_ANGLECOM (0xFFFFU)
#define AS5047D_CMD_NOP           (0x0000U) /**< SPI NOP frame with parity                 */
#define AS5047D_EF_BIT            (0x4000U) /**< Bit 14 — Error Flag mask                  */
#define AS5047D_ANGLE_MASK        (0x3FFFU) /**< Bits 13:0 — 14-bit angle data mask        */
#define FOC_ENCODER_CPR           (16384.0F)/**< 14-bit encoder resolution (2^14 counts/rev)*/

/*
 * GENERAL MATH CONSTANTS
 */
#define FOC_TWO_PI             (6.28318530F)  /**< 2π                       */
#define FOC_PI_F               (3.14159265F)  /**< π                        */
#define FOC_SQRT3              (1.73205080F)  /**< √3                       */
#define FOC_SQRT3_DIV2         (0.86602540F)  /**< √3 / 2                   */
#define FOC_ONE_DIV_SQRT3      (0.57735027F)  /**< 1 / √3                   */

/** Clamp macro — parenthesised for MISRA Rule 20.7 compliance. */
#define FOC_CLAMP(x, lo, hi)   (((x) < (lo)) ? (lo) : (((x) > (hi)) ? (hi) : (x)))

#endif /* INC_CONFIG_H_ */
