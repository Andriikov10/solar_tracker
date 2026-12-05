Solar Tracker v1.6.2 (Arduino)
Firmware for an automated dual-axis solar tracker with real-time power telemetry, TFT graphical interface, RTC-based seasonal night mode, and built-in motor protection.
---
Key Features
Differential Dual-Axis Kinematics: Uses a 4-quadrant photoresistor array (`UR`, `UL`, `DR`, `DL`) and differential motor mixing (`lr_speed ± ud_speed`) to align the solar panel.
Pulse-Width Step Tracking: Moves in controlled bursts (`120 ms` pulse / `400 ms` pause by default) with configurable deadband and PWM limits to prevent hunting and mechanical overshoot.
EEPROM Sensor Calibration: One-button or serial zero-level calibration that equalizes sensor offsets and saves them permanently to EEPROM.
Real-Time Power Telemetry (INA219): Measures bus voltage ($V$), current ($mA$), instantaneous power ($mW$), daily energy ($Wh$), and cumulative energy ($Wh$).
TFT Display & Live Power Graph (ST7789): 240×240 IPS display showing system status, RTC time/temperature, telemetry readouts, motor PWM values, and a rolling power generation history graph.
Seasonal Night Mode (DS3231 RTC): Automatically pauses tracking during nighttime hours with a customizable month-by-month schedule, plus automatic daily energy counter resets at midnight.
Safety Lockout Protection: Stops movement in low-light conditions (`DARK`) and triggers a 60-second cooldown (`LOCK`) if the tracker executes 150 consecutive pulses without reaching alignment.
---
Hardware & Pinout
Microcontroller & Modules
MCU: Arduino (ATmega328P / Nano / Uno compatible)
Motor Driver: L298N Dual H-Bridge
Display: 1.3" or 1.54" ST7789 TFT (240×240, SPI)
Power Sensor: INA219 High-Side DC Current/Voltage Sensor (I2C)
RTC: DS3231 Real-Time Clock with temperature sensor (I2C, address `0x68`)
Light Sensors: 4× Photoresistors (LDRs) in voltage divider configuration
Pin Connections
Component	Pin / Signal	Arduino Pin	Notes
Left Motor (L298N)	`IN1`	`D2`	Direction control
	`IN2`	`D4`	Direction control
	`ENA` (PWM)	`D3`	Speed control
Right Motor (L298N)	`IN1`	`D5`	Direction control
	`IN2`	`D7`	Direction control
	`ENB` (PWM)	`D6`	Speed control
Photoresistors	Upper Right (`UR`)	`A0`	Analog input
	Lower Right (`DR`)	`A1`	Analog input
	Upper Left (`UL`)	`A2`	Analog input
	Lower Left (`DL`)	`A3`	Analog input
Display (ST7789)	`DC`	`D9`	Data/Command
	`RST`	`D10`	Reset
	`SCK` / `MOSI`	`D13` / `D11`	Hardware SPI
I2C Bus	`SDA` / `SCL`	`A4` / `A5`	Shared by INA219 & DS3231
Control Buttons	`MODE`	`D8`	Active LOW (`INPUT_PULLUP`)
	`CAL`	`D12`	Active LOW (`INPUT_PULLUP`)
---
Required Libraries
Install the following libraries via the Arduino Library Manager or GitHub before compiling:
`Wire` (Built-in)
`SPI` (Built-in)
`EEPROM` (Built-in)
Adafruit INA219 (`Adafruit_INA219.h`)
Adafruit GFX Library (`Adafruit_GFX.h`)
Arduino_ST7789_Fast (`Arduino_ST7789_Fast.h`)
---
Controls & Interface
Physical Buttons
Buttons connect between the respective digital pin and `GND`. A long press is defined as holding the button for 2 seconds (`2000 ms`).
Button	Short Press	Long Press (≥ 2s)
CAL (`D12`)	—	Calibrates photoresistor zero-levels and saves offsets to EEPROM (`CAL OK`).
MODE (`D8`)	Toggles Night Mode ON/OFF (`NIGHT ON` / `NIGHT OFF`).	Resets both daily and total energy ($Wh$) counters (`WH RESET`).
Serial Monitor Commands (`115200 baud`)
You can control and configure the tracker via the Serial Monitor:
`c` or `C` — Run sensor calibration and save offsets to EEPROM.
`r` or `R` — Reset total and daily energy ($Wh$) counters.
`n` or `N` — Toggle Night Mode enable/disable.
`s` or `S` — Sync DS3231 RTC time to the sketch's compile date and time.
`TYYMMDDhhmmss` — Manually set the RTC date and time (e.g., `T261205143000` for Dec 5, 2026, 14:30:00).
---
Tracker States
The top-right corner of the TFT screen displays the current operational state:
`ALIGN` (Cyan): The sun is centered within the configured `deadband`. Motors are stopped.
`TRACK` (Green): Actively pulsing motors to align the panel with the light source.
`DARK` (Light Blue): Total light across all 4 sensors is below `min_total_light` (`200`). Tracking is paused.
`LOCK` (Red): Safety lockout triggered after reaching `max_pulses` (`150`) without achieving alignment. Pauses for `60 seconds` before retrying.
`NIGHT` (Magenta): Night mode is active based on the DS3231 RTC schedule.
---
Configuration (`s_cfg`)
Key operational parameters can be tuned directly in the `s_cfg` struct at the top of the sketch:
Tracking & Motors:
`deadband = 25`: Minimum light difference required to trigger movement.
`speed_gain = 0.8f`: Proportional gain applied to the sensor error.
`min_pwm = 150` / `max_pwm = 230`: Minimum PWM threshold to overcome motor stall torque and maximum speed cap.
`move_pulse_ms = 120` / `pause_ms = 400`: Duration of motor drive pulses and measurement pauses.
Safety Limits:
`min_total_light = 200`: Minimum combined ADC reading required for daytime operation.
`max_pulses = 150`: Maximum consecutive movement pulses before entering lockout.
`lockout_ms = 60000UL`: Lockout recovery duration in milliseconds.
Seasonal Night Schedule:
`night_month_start[12]` & `night_month_end[12]`: Arrays defining sunset/sunrise sleep hours for each month (January to December). Set an entry to `255` to fall back to `night_start_h` (`21`) and `night_end_h` (`6`).
