/*
 * log2.c
 *
 * Created on: Apr 14, 2026
 * Author: fgok5
 *
 * @brief   RAM logger implementation and test-scenario wrappers.
 *
 * The global g_log2a buffer lives here. All write wrappers call the
 * inline LOG2A_Write() defined in log2.h and simply map FOC_State_t
 * fields to the 9 fixed logger channels.
 */


#include "foc2.h"   /* Must be included before log2.h so FOC_State_t is known. */
#include "log2.h"
#include "main.h"
#include <string.h> /* memset */

/*
 * GLOBAL LOGGER — single instance allocated here
 */
LOG2A_Buffer_t g_log2a;

/*
 * PUBLIC API IMPLEMENTATION
 */

void LOG2A_Init(void)
{
    /* Zero out the entire buffer and all control fields. */
    memset((void*)&g_log2a, 0, sizeof(LOG2A_Buffer_t));
}

void LOG2A_Trigger(void)
{
    /* Reset write position and arm the one-shot capture. */
    g_log2a.head      = 0U;
    g_log2a.count     = 0U;
    g_log2a.full      = 0U;
    g_log2a.triggered = 1U;
}

void LOG2A_Clear(void)
{
    /* Disarm the logger and reset counters without starting a new capture. */
    g_log2a.head      = 0U;
    g_log2a.count     = 0U;
    g_log2a.full      = 0U;
    g_log2a.triggered = 0U;
}

uint8_t LOG2A_IsFull(void)
{
    return g_log2a.full;
}

uint16_t LOG2A_GetCount(void)
{
    return g_log2a.count;
}

void LOG2A_GetDumpInfo(const void **out_addr, uint32_t *out_bytes)
{
    if (out_addr  != NULL) { *out_addr  = (const void *)&g_log2a.buf[0]; }
    if (out_bytes != NULL) { *out_bytes = (uint32_t)sizeof(g_log2a.buf); }
}

/*
 * TEST-SCENARIO WRAPPERS
 *
 * Channel mapping reminder (see LOG2A_CH_xxx in log2.h):
 *   0=Ia  1=Ib  2=Id  3=Iq  4=Vd  5=Vq  6=θ  7=ω  8=cycles
 */

/**
 * @brief Log raw ADC counts for phase A and B — for adc_test.py.
 *
 * Used to characterise shunt amplifier noise floor while the motor is stationary.
 * Channels 2–7 are zeroed; channel 8 holds the DWT timestamp.
 */

void LOG_Test_ADC_Noise(FOC_State_t *foc)
{
    LOG2A_Write(
        (float)foc->current_sensor.adc_raw_a,  /* CH0: raw ADC phase A */
        (float)foc->current_sensor.adc_raw_b,  /* CH1: raw ADC phase B */
        0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,   /* CH2–7: unused        */
        DWT->CYCCNT                             /* CH8: timestamp       */
    );
}

/**
 * @brief Log raw encoder angle and electrical angle — for encoder_test.py.
 *
 * Used to verify 14-bit wrap behaviour and SPI read integrity across a full
 * mechanical revolution.
 */
void LOG_Test_Encoder_Wrap(FOC_State_t *foc)
{
    LOG2A_Write(
        (float)foc->angle_sensor.raw_angle,         /* CH0: 14-bit raw count   */
        foc->angle_sensor.elec_angle_rad,           /* CH1: electrical angle   */
        0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,        /* CH2–7: unused           */
        DWT->CYCCNT                                  /* CH8: timestamp          */
    );
}

/**
 * @brief Log full open-loop FOC signals — for open_loop_test.py.
 *
 * Captures phase currents, dq currents, electrical angle, filtered speed,
 * and the SPI error flag so open-loop waveform quality can be assessed.
 */
void LOG_Test_OpenLoop_FOC(FOC_State_t *foc)
{
    LOG2A_Write(
        foc->current_sensor.Ia,                         /* CH0: phase A current [A]      */
        foc->current_sensor.Ib,                         /* CH1: phase B current [A]      */
        foc->current_sensor.Ic,                         /* CH2: phase C current [A]      */
        foc->transform.Id,                              /* CH3: d-axis current [A]       */
        foc->transform.Iq,                              /* CH4: q-axis current [A]       */
        foc->angle_sensor.elec_angle_rad,               /* CH5: electrical angle [rad]   */
        foc->speed_loop.mech_speed_filtered_rpm,        /* CH6: filtered speed [RPM]     */
        (float)foc->angle_sensor.spi_error_flag,        /* CH7: SPI error flag (0 or 1)  */
        DWT->CYCCNT                                     /* CH8: timestamp                */
    );
}

/**
 * @brief Log alignment-phase voltages and encoder offset — for alignment_test.py.
 *
 * Captures the applied d-axis voltage, mechanical angle at lock, and the
 * computed encoder offset so the two-point alignment result can be verified.
 */
void LOG_Test_Alignment(FOC_State_t *foc)
{
    LOG2A_Write(
        0.0f,                                    /* CH0: unused                        */
        0.0f,                                    /* CH1: unused                        */
        0.0f,                                    /* CH2: unused                        */
        foc->transform.Vd,                       /* CH3: applied d-axis voltage [V]    */
        0.0f,                                    /* CH4: unused                        */
        foc->angle_sensor.mech_angle_rad,        /* CH5: mechanical angle at lock [rad]*/
        foc->angle_sensor.angle_offset_rad,      /* CH6: computed encoder offset [rad] */
        0.0f,                                    /* CH7: unused                        */
        foc->align_counter                       /* CH8: alignment tick counter        */
    );
}

/**
 * @brief Log closed-loop FOC control signals — for grafik.py (Phase 5).
 *
 * Captures the Iq PI controller internal state alongside the full dq current
 * and voltage vectors so controller tuning can be visualised in real time.
 */
void LOG_Test_ClosedLoop_FOC(FOC_State_t *foc)
{
    LOG2A_Write(
        foc->pi_iq.error,                           /* CH0: Iq PI error term [A]         */
        foc->pi_iq.integral,                        /* CH1: Iq PI integral state         */
        foc->transform.Id,                          /* CH2: d-axis current [A]           */
        foc->transform.Iq,                          /* CH3: q-axis current [A]           */
        foc->transform.Vd,                          /* CH4: d-axis voltage demand [V]    */
        foc->transform.Vq,                          /* CH5: q-axis voltage demand [V]    */
        foc->angle_sensor.elec_angle_rad,           /* CH6: electrical angle [rad]       */
        foc->speed_loop.mech_speed_filtered_rpm,    /* CH7: filtered speed [RPM]         */
        0U                                          /* CH8: unused                       */
    );
}

/**
 * @brief Log DWT profiler timestamps for all FOC pipeline stages — for dwt_profiling.py.
 *
 * Uses a C99-compliant type-pun (union) to reinterpret the uint32_t DWT ticks
 * as floats, avoiding strict-aliasing violations. The 9th channel holds the
 * end-of-ISR timestamp captured live at call time.
 */
void LOG_Test_DWT_Profile(FOC_State_t *foc)
{
    /* C99 type-pun: reinterpret uint32_t DWT ticks as float bits.
     * Using a union avoids the strict-aliasing UB of a direct pointer cast. */
    union { uint32_t u; float f; } p[8];

    p[0].u = foc->profiler.t_start;        /* Pipeline start                  */
    p[1].u = foc->profiler.t_spi_trig;     /* After SPI DMA trigger           */
    p[2].u = foc->profiler.t_adc_read;     /* After ADC read                  */
    p[3].u = foc->profiler.t_spi_read;     /* After SPI angle read            */
    p[4].u = foc->profiler.t_clarke_park;  /* After CORDIC + Clarke + Park    */
    p[5].u = foc->profiler.t_pi;           /* After PI controllers            */
    p[6].u = foc->profiler.t_svpwm;        /* After Inverse Park + SVPWM      */
    p[7].u = foc->profiler.t_ccr;          /* After CCR register write        */

    LOG2A_Write(
        p[0].f, p[1].f, p[2].f, p[3].f,
        p[4].f, p[5].f, p[6].f, p[7].f,
        DWT->CYCCNT   /* CH8: end-of-ISR timestamp */
    );
}
