# Results & Hardware Validation

This directory contains the physical validation, telemetry logs, and oscilloscope captures of the AntigravityFOC controller. The results demonstrate the successful implementation of a high-frequency (40 kHz) bare-metal FOC algorithm driving an ultra-low inductance (**3 µH**) BLDC motor.

## 🎬 Video Demonstration

### Motor Spin-Up (Step Response)
**File:** `Step_response.mp4`

This video demonstrates the physical step response of the motor being commanded from 0 to 4000 RPM. Notice the lack of "cogging" or harsh vibrations typical of standard block-commutation ESCs. The motor behaves like a high-end industrial servo, showcasing a smooth, critically damped acceleration profile with the characteristic high-frequency FOC acoustic signature.

---

## 📊 Telemetry Data (Control Theory Validation)

The following graphs were generated using our custom Python RAM-logger, which extracts data directly from the STM32G4 memory without interrupting the 40 kHz control loop.

### 1. Speed Loop Step Response
**File:** `Figure-3` (4000 RPM Step Response)

![Speed Step Response](Figure-3.png)

* **Analysis:** This graph proves the stability of the outer PI speed loop. The motor accelerates to the 4000 RPM target with a perfectly smooth, critically damped curve. There is absolutely **zero overshoot** and no ringing, which proves that the PI coefficients and the velocity estimator (downsampled angle delta + IIR filter) are optimally tuned.

### 2. Inner Loop D-Q Axes Currents
**File:** `Figure-4` (Current Values during Step Response)

![D-Q Currents](Figure-4.png)

* **Analysis:** This showcases the core FOC performance. 
  * The **Id (Magnetizing Current)** is kept tightly around 0 Amps, strictly adhering to the Maximum Torque Per Ampere (MTPA) principle. 
  * The **Iq (Torque Current)** correctly rises to provide the necessary acceleration torque and settles down once the target speed is reached. The visible high-frequency ripple is the physical reality of driving a 3 µH drone motor and proves the system is managing the extreme current dynamics successfully.

---

## 🔬 Oscilloscope Captures (Hardware Validation)

To prove that our CORDIC math and hardware PWM timers are generating the correct physical signals, we probed the power stage directly.

### 1. Space Vector PWM (SVPWM) Saddle Wave
**File:** `Figure-1` (SVPWM Saddle Graph)

![SVPWM Saddle Wave](Figure-1.png)

* **Analysis:** Measured between one Phase and GND (with a low-pass filter). The characteristic "double-hump" (M-shape) confirms that our `FOC_SVPWM` algorithm is correctly computing and injecting the min-max zero-sequence offset. This maximizes the DC bus utilization and centers the PWM signals perfectly.

### 2. Line-to-Line Pure Sine Wave
**File:** `Figure-2` (Phase A - Phase B Sine Wave)

![Pure Sine Wave](Figure-2.png)

* **Analysis:** Measured as the differential voltage between Phase A and Phase B. Because the zero-sequence harmonics (seen in Figure 1) are injected equally into all three phases, they mathematically cancel out when measured line-to-line. The result is a **pure, undistorted sine wave** delivered directly to the motor coils, which is the ultimate goal of Field-Oriented Control.