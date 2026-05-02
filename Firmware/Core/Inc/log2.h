/*
 * log2.h
 *
 * Created on: Apr 14, 2026
 * Author: fgok5
 *
 * @brief   Interrupt-Safe RAM Logger
 *
 * ARCHITECTURE:
 *   FOC ISR → LOG2A_Write() → RAM ring buffer (float[])
 *   Trigger: call LOG2A_Trigger() from the main loop → N samples are recorded → stops automatically.
 *   Debugger → RAM dump → .bin export
 *   PC: bin_to_csv.py → .csv → plot_log.py → graph
 *
 * CONSTRAINTS:
 *   - LOG2A_Write() is called from within an ISR: must be atomic and non-blocking.
 *   - DMA, UART, and printf must NOT be used.
 *   - Recording stops automatically once the buffer is full (one-shot mode).
 */

#ifndef INC_LOG2A_H_
#define INC_LOG2A_H_

#include <stdint.h>
#include <stddef.h>
#include "config2.h"

/*
 * CHANNEL INDICES
 * Each sample contains LOG2A_CHANNEL_COUNT float values.
 */
#define LOG2A_CH_IA      (0U)   /**< Phase A current        [A]    */
#define LOG2A_CH_IB      (1U)   /**< Phase B current        [A]    */
#define LOG2A_CH_ID      (2U)   /**< D-axis current         [A]    */
#define LOG2A_CH_IQ      (3U)   /**< Q-axis current         [A]    */
#define LOG2A_CH_VD      (4U)   /**< D-axis voltage         [V]    */
#define LOG2A_CH_VQ      (5U)   /**< Q-axis voltage         [V]    */
#define LOG2A_CH_THETA   (6U)   /**< Electrical angle       [rad]  */
#define LOG2A_CH_OMEGA   (7U)   /**< Mechanical speed       [RPM]  */
#define LOG2A_CH_CYCLES  (8U)   /**< DWT CPU cycle counter  [tick] */

/*
 * DATA STRUCTURES
 */

/**
 * @brief A single log sample: LOG2A_CHANNEL_COUNT float channels.
 */
typedef struct
{
    float data[LOG2A_CHANNEL_COUNT]; /**< Channel data indexed by LOG2A_CH_xxx */
} LOG2A_Sample_t;

/**
 * @brief RAM logger ring buffer state.
 *
 * Declared volatile so the compiler does not optimise away writes
 * that are only observed via the debugger memory dump.
 */
typedef struct
{
    volatile LOG2A_Sample_t buf[LOG2A_BUFFER_SAMPLES]; /**< Sample storage array              */
    volatile uint16_t       head;                      /**< Next write index                  */
    volatile uint16_t       count;                     /**< Number of samples written so far  */
    volatile uint8_t        triggered;                 /**< 1 = recording active              */
    volatile uint8_t        full;                      /**< 1 = buffer full, ready for dump   */
} LOG2A_Buffer_t;

/*
 * GLOBAL LOGGER INSTANCE
 * Defined in log2.c; accessed by both the ISR and main loop.
 */
extern LOG2A_Buffer_t g_log2a;

/* =========================================================
 * PUBLIC API
 * ========================================================= */

/** @brief Zero the buffer and reset all state. Call once at startup. */
void LOG2A_Init(void);

/** @brief Arm the logger; recording starts on the next LOG2A_Write() call. */
void LOG2A_Trigger(void);

/** @brief Disarm the logger and reset the buffer without starting a new capture. */
void LOG2A_Clear(void);

/** @brief Return 1 if the buffer has been filled since the last trigger, 0 otherwise. */
uint8_t LOG2A_IsFull(void);

/** @brief Return the number of samples written since the last trigger. */
uint16_t LOG2A_GetCount(void);

/**
 * @brief Return the base address and byte size of the sample buffer for a debugger dump.
 * @param out_addr  Set to the start address of buf[].
 * @param out_bytes Set to sizeof(buf).
 */
void LOG2A_GetDumpInfo(const void **out_addr, uint32_t *out_bytes);

/*
 * INLINE API — Zero-overhead write functions for ISR use
 */

/**
 * @brief Write a raw float array to the logger — intended for calibration phases.
 *
 * Returns immediately if triggered == 0 or the buffer is already full.
 *
 * @param sample  Pointer to an array of LOG2A_CHANNEL_COUNT floats.
 */
static inline void LOG2A_WriteRaw(const float sample[LOG2A_CHANNEL_COUNT])
{
    if (g_log2a.triggered == 0U || g_log2a.full != 0U)
    {
        return;
    }

    uint16_t idx = g_log2a.head;

    /* The compiler will unroll this loop automatically (-O2 / -O3). */
    for (uint8_t i = 0; i < LOG2A_CHANNEL_COUNT; i++)
    {
        g_log2a.buf[idx].data[i] = sample[i];
    }

    idx++;
    if (idx >= LOG2A_BUFFER_SAMPLES)
    {
        /* Buffer is now full; disarm the logger (one-shot behaviour). */
        g_log2a.full      = 1U;
        g_log2a.triggered = 0U;
    }
    else
    {
        g_log2a.head  = idx;
        g_log2a.count = idx;
    }
}

/**
 * @brief Write one FOC sample to the logger — called from the TIM1 ISR.
 *
 * Returns in fewer than 5 cycles when triggered == 0.
 *
 * @param ia      Phase A current [A]
 * @param ib      Phase B current [A]
 * @param id      D-axis current [A]
 * @param iq      Q-axis current [A]
 * @param vd      D-axis voltage [V]
 * @param vq      Q-axis voltage [V]
 * @param theta   Electrical angle [rad]
 * @param omega   Mechanical speed [RPM]
 * @param cycles  DWT cycle counter snapshot [ticks]
 */
static inline void LOG2A_Write(float ia, float ib,
                               float id, float iq,
                               float vd, float vq,
                               float theta, float omega,
                               uint32_t cycles)
{
    if (g_log2a.triggered == 0U || g_log2a.full != 0U)
    {
        return;
    }

    uint16_t idx = g_log2a.head;

    g_log2a.buf[idx].data[LOG2A_CH_IA]     = ia;
    g_log2a.buf[idx].data[LOG2A_CH_IB]     = ib;
    g_log2a.buf[idx].data[LOG2A_CH_ID]     = id;
    g_log2a.buf[idx].data[LOG2A_CH_IQ]     = iq;
    g_log2a.buf[idx].data[LOG2A_CH_VD]     = vd;
    g_log2a.buf[idx].data[LOG2A_CH_VQ]     = vq;
    g_log2a.buf[idx].data[LOG2A_CH_THETA]  = theta;
    g_log2a.buf[idx].data[LOG2A_CH_OMEGA]  = omega;
    g_log2a.buf[idx].data[LOG2A_CH_CYCLES] = (float)cycles;

    idx++;
    if (idx >= LOG2A_BUFFER_SAMPLES)
    {
        /* Buffer is now full; disarm the logger (one-shot behaviour). */
        g_log2a.full      = 1U;
        g_log2a.triggered = 0U;
    }
    else
    {
        g_log2a.head  = idx;
        g_log2a.count = idx;
    }
}


/*
 * TEST-SCENARIO WRAPPER FUNCTIONS
 * Each wrapper packs the relevant signals into the 9-channel
 * LOG2A_Write() call for a specific Python analysis script.
 */
void LOG_Test_ADC_Noise(FOC_State_t *foc);      /**< Feeds adc_test.py        */
void LOG_Test_Encoder_Wrap(FOC_State_t *foc);   /**< Feeds encoder_test.py    */
void LOG_Test_DWT_Profile(FOC_State_t *foc);    /**< Feeds dwt_profiling.py   */
void LOG_Test_OpenLoop_FOC(FOC_State_t *foc);   /**< Feeds open_loop_test.py  */
void LOG_Test_Alignment(FOC_State_t *foc);      /**< Feeds alignment_test.py  */
void LOG_Test_ClosedLoop_FOC(FOC_State_t *foc); /**< Feeds grafik.py          */

#endif /* INC_LOG2A_H_ */
