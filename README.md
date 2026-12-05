# Solar Tracker v1.2

Dual-axis solar tracker firmware for Arduino featuring real-time power/energy telemetry, an ST7789 TFT graphical interface, RTC-based seasonal night scheduling, and EEPROM sensor calibration[cite: 1].

## Features

- **Dual-Axis Sun Tracking:** Uses 4 photoresistors (Upper-Right, Upper-Left, Lower-Left, Lower-Right) with differential driving via an L298N H-bridge motor driver[cite: 1].
- **Sensor Calibration:** Automatic zero-level offset calibration across all 4 photoresistors saved persistently to EEPROM[cite: 1].
- **Power & Energy Monitoring:** Integrates an INA219 current/voltage sensor to measure bus/load voltage (V), current (mA), instantaneous power (mW), daily energy yield (Wh), and total cumulative energy (Wh)[cite: 1].
- **TFT Display & Live Graph:** Renders real-time telemetry, system status, date/time, temperature, and a scrolling 160x120 power history graph on a 240x240 ST7789 SPI display[cite: 1].
- **Seasonal Night Mode:** Uses a DS3231 RTC module to automatically pause tracking during nighttime hours, with customizable monthly sunrise/sunset schedules and automatic daily Wh counter resets at midnight[cite: 1].
- **Safety Protections:** Includes low-light sleep mode (`DARK`) and a consecutive pulse limit (`LOCK`) that triggers a 60-second motor cooldown if alignment is not achieved within 150 steps[cite: 1].

---

## Hardware & Pinout

| Component | Pin / Interface | Arduino Pin | Notes |
| :--- | :--- | :--- | :--- |
| **Left Motor (L298N)** | IN1 / IN2 / ENA (PWM) | `D2` / `D4` / `D3` | Differential left drive[cite: 1] |
| **Right Motor (L298N)** | IN1 / IN2 / ENB (PWM) | `D5` / `D7` / `D6` | Differential right drive[cite: 1] |
| **Photoresistor UR** | Analog Input | `A0` | Upper-Right sensor[cite: 1] |
| **Photoresistor DR** | Analog Input | `A1` | Lower-Right sensor[cite: 1] |
| **Photoresistor UL** | Analog Input | `A2` | Upper-Left sensor[cite: 1] |
| **Photoresistor DL** | Analog Input | `A3` | Lower-Left sensor[cite: 1] |
| **ST7789 TFT Display** | DC / RST | `D9` / `D10` | 240x240 resolution (Hardware SPI: SDA/MOSI `D11`, SCL/SCK `D13`)[cite: 1] |
| **CAL Button** | Digital Input (`INPUT_PULLUP`) | `D12` | Active LOW (connect to GND)[cite: 1] |
| **MODE Button** | Digital Input (`INPUT_PULLUP`) | `D8` | Active LOW (connect to GND)[cite: 1] |
| **INA219 Wattmeter** | I2C (`SDA` / `SCL`) | `A4` / `A5` | Default I2C address `0x40`[cite: 1] |
| **DS3231 RTC** | I2C (`SDA` / `SCL`) | `A4` / `A5` | I2C address `0x68` (also provides ambient temperature)[cite: 1] |

---

## Required Libraries

Install the following libraries via the Arduino Library Manager or GitHub before compiling:
- `Wire` (Built-in)[cite: 1]
- `SPI` (Built-in)[cite: 1]
- `EEPROM` (Built-in)[cite: 1]
- **Adafruit INA219** (`Adafruit_INA219.h`)[cite: 1]
- **Adafruit GFX Library** (`Adafruit_GFX.h`)[cite: 1]
- **Arduino_ST7789_Fast** (`Arduino_ST7789_Fast.h`)[cite: 1]

---

## Controls & Interface

### Physical Buttons
- **`CAL` (`D12`):**
  - **Long press (2s):** Stops motors, samples ambient light on all 4 sensors, computes balancing offsets, and saves calibration data to EEPROM (`CAL OK`)[cite: 1].
- **`MODE` (`D8`):**
  - **Short press:** Toggles Night Mode schedule on/off (`NIGHT ON` / `NIGHT OFF`)[cite: 1].
  - **Long press (2s):** Resets both daily and total energy (Wh) counters (`WH RESET`)[cite: 1].

### Serial Commands (`115200 baud`)
Open the Serial Monitor at **115200 baud** to view live telemetry or send commands:
- `c` / `C` — Run sensor calibration and save to EEPROM[cite: 1].
- `r` / `R` — Reset daily and total energy (Wh) counters[cite: 1].
- `n` / `N` — Toggle Night Mode on/off[cite: 1].
- `s` / `S` — Set DS3231 RTC time to the sketch compile date/time[cite: 1].
- `TYYMMDDhhmmss` — Manually set RTC time (e.g., `T261205143000` for Dec 5, 2026, 14:30:00)[cite: 1].

### Tracker States (Top-Right Display Indicator)
- **`ALIGN` (Cyan):** Sun is centered within the configured deadband (`±25`)[cite: 1].
- **`TRACK` (Green):** Actively pulsing motors toward the light source[cite: 1].
- **`DARK` (Light Blue):** Total light sum is below `min_total_light` (`200`); motors paused[cite: 1].
- **`LOCK` (Red):** Reached `max_pulses` (`150`) without achieving alignment; motors locked out for 60 seconds[cite: 1].
- **`NIGHT` (Magenta):** Tracking paused according to the RTC monthly night schedule[cite: 1].

---

## Configuration Parameters (`s_cfg`)

Key tuning parameters can be adjusted in the `s_cfg` struct at the top of `solar_test4.ino`:
- `deadband = 25` — Minimum light difference threshold before triggering motor movement[cite: 1].
- `speed_gain = 0.8f` — Proportional gain applied to sensor error[cite: 1].
- `min_pwm = 150` / `max_pwm = 230` — Motor PWM duty cycle limits (`0–255`)[cite: 1].
- `move_pulse_ms = 120` / `pause_ms = 400` — Duration of each motor step pulse and pause between sensor readings[cite: 1].
- `min_total_light = 200` — Minimum combined ADC reading across all 4 sensors required for tracking[cite: 1].
- `max_pulses = 150` / `lockout_ms = 60000` — Consecutive step limit and lockout cooldown duration[cite: 1].
- `night_month_start[12]` / `night_month_end[12]` — Hour-of-day arrays (Jan–Dec) defining nighttime sleep windows[cite: 1].
