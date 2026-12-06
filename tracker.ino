#include <Wire.h>
#include <SPI.h>
#include "Adafruit_INA219.h" //модуль дісплея
#include <EEPROM.h>
// піни дісплея
#define TFT_DC  9
#define TFT_RST 10
#define SCR_WD  240
#define SCR_HT  240
#include <Adafruit_GFX.h>
#include "Arduino_ST7789_Fast.h"

// адреси сенергонезалежної пам'я для зберігання колібрувальних даних
const int EEPROM_ADDR_FOTO_UR = 0;
const int EEPROM_ADDR_FOTO_UL = EEPROM_ADDR_FOTO_UR + sizeof(int);
const int EEPROM_ADDR_FOTO_DR = EEPROM_ADDR_FOTO_UL + sizeof(int);
const int EEPROM_ADDR_FOTO_DL = EEPROM_ADDR_FOTO_DR + sizeof(int);

/** Конфігурація моторів */
struct s_motor_cfg {
  byte in1, in2, pwm;
};

/*** Загальна конфігурація ***/
struct s_cfg {
  // L298N: IN1, IN2, ENA/ENB (ШІМ)
  s_motor_cfg motor_l = {2, 4, 3}; // лівий драйвер мотора
  s_motor_cfg motor_r = {5, 7, 6}; // правий драйвер мотора

  // Фотосенсори
  byte foto_ur = A0; // верхній правий
  byte foto_ul = A2; // верхній лівий
  byte foto_dl = A3; // нижній лівий
  byte foto_dr = A1; // нижній правий

  // Кнопки (замикаються на GND).
  byte key_calibration = 12; // CAL: утримання = калібрування
  byte key_mode = 8;         // MODE: коротко = нічний режим, утримання = скидання Wh
  unsigned long long_press_ms = 2000UL; // тривалість "довгого" натискання

  // Адреси в EEPROM
  int eeprom_a_corr_foto_ur = EEPROM_ADDR_FOTO_UR;
  int eeprom_a_corr_foto_ul = EEPROM_ADDR_FOTO_UL;
  int eeprom_a_corr_foto_dr = EEPROM_ADDR_FOTO_DR;
  int eeprom_a_corr_foto_dl = EEPROM_ADDR_FOTO_DL;

  // Налаштування керування моторами
  int deadband = 25;          // мертва зона різниці світла
  float speed_gain = 0.8f;    // підсилення сигналу помилки
  int min_pwm = 150;          // мінімальний ШІМ
  int max_pwm = 230;          // обмеження максимальної швидкості (0..255)
  unsigned long move_pulse_ms = 120; // тривалість імпульсу руху (мс)
  unsigned long pause_ms = 400;      // пауза між кроками стеження (мс)

  // Фотосенсори
  byte adc_samples = 4;       // кількість усереднень на один датчик

  // Захист
  int min_total_light = 200;  // сума 4 датчиків нижче цього значення -> не рухаємось
  unsigned int max_pulses = 150;          // макс. імпульсів поспіль без досягнення мертвої зони
  unsigned long lockout_ms = 60000UL;     // пауза після спрацювання захисту (мс)

  // Нічний режим (за часом DS3231): у цей проміжок трекер не рухається.
  // Працює лише якщо годинник встановлений.
  // 255 = значення за замовчуванням (night_start_h -- night_end_h).
  bool night_enabled = true;
  byte night_start_h = 21; // за замовчуванням: година початку (включно)
  byte night_end_h   = 6;  // за замовчуванням: година кінця (не включно)

  // Окремі періоди по місяцях (індекс 0 = січень .. 11 = грудень):
  // {початок, кінець} або {255, 255} для періоду за замовчуванням
  byte night_month_start[12] = {
     15,  16,  18,  20, // січ, лют, бер, кві
     21,  21,  21,  21, // тра, чер, лип, сер
     20,  18,  16,  15  // вер, жов, лис, гру
  };
  byte night_month_end[12] = {
      9,   8,   7,   6, // січ, лют, бер, кві
      5,   5,   5,   5, // тра, чер, лип, сер
      6,   7,   8,   9  // вер, жов, лис, гру
  };

  // Дисплей
  unsigned long graph_interval_ms = 5000UL; // крок графіка
  unsigned long text_interval_ms = 500UL;   // оновлення цифр
};

s_cfg cfg;

/** Клас кінематики **/
class c_kinemat {
  private:
    int moto_l_speed = 0;
    int moto_r_speed = 0;

    int applyPwmLimits(int cmd) {
      if (cmd == 0) return 0;
      int dir = (cmd > 0) ? 1 : -1;
      int mag = abs(cmd);
      mag = constrain(mag, cfg.min_pwm, cfg.max_pwm);
      return dir * mag;
    }

  public:
    void setSpeed(int lr_speed, int ud_speed) {
      int raw_l = constrain(lr_speed + ud_speed, -255, 255);
      int raw_r = constrain(-lr_speed + ud_speed, -255, 255);

      this->moto_l_speed = applyPwmLimits(raw_l);
      this->moto_r_speed = applyPwmLimits(raw_r);
      this->motorTurnLoop();
    }

    void stop() {
      this->moto_l_speed = 0;
      this->moto_r_speed = 0;
      this->motorTurnLoop();
    }

    int getLeftPwm()  { return moto_l_speed; }
    int getRightPwm() { return moto_r_speed; }

    void setup() {
      pinMode(cfg.motor_l.in1, OUTPUT);
      pinMode(cfg.motor_l.in2, OUTPUT);
      pinMode(cfg.motor_l.pwm, OUTPUT);
      pinMode(cfg.motor_r.in1, OUTPUT);
      pinMode(cfg.motor_r.in2, OUTPUT);
      pinMode(cfg.motor_r.pwm, OUTPUT);
      this->stop();
    }

    void motorTurnLoop() {
      if (this->moto_l_speed == 0) {
        digitalWrite(cfg.motor_l.in1, LOW);
        digitalWrite(cfg.motor_l.in2, LOW);
      } else {
        digitalWrite(cfg.motor_l.in1, (this->moto_l_speed > 0 ? HIGH : LOW));
        digitalWrite(cfg.motor_l.in2, (this->moto_l_speed > 0 ? LOW : HIGH));
      }
      analogWrite(cfg.motor_l.pwm, abs(this->moto_l_speed));

      if (this->moto_r_speed == 0) {
        digitalWrite(cfg.motor_r.in1, LOW);
        digitalWrite(cfg.motor_r.in2, LOW);
      } else {
        digitalWrite(cfg.motor_r.in1, (this->moto_r_speed > 0 ? HIGH : LOW));
        digitalWrite(cfg.motor_r.in2, (this->moto_r_speed > 0 ? LOW : HIGH));
      }
      analogWrite(cfg.motor_r.pwm, abs(this->moto_r_speed));
    }
};

/** Клас фотосенсорів **/
class c_foto {
  private:
    int corr_ur = 0;
    int corr_ul = 0;
    int corr_dr = 0;
    int corr_dl = 0;

    int v_ur = 0, v_ul = 0, v_dr = 0, v_dl = 0;

    int readAvg(byte pin) {
      analogRead(pin);
      long sum = 0;
      for (byte i = 0; i < cfg.adc_samples; i++) {
        sum += analogRead(pin);
      }
      return (int)(sum / cfg.adc_samples);
    }

  public:
    void setup() {
      pinMode(cfg.foto_ur, INPUT);
      pinMode(cfg.foto_ul, INPUT);
      pinMode(cfg.foto_dr, INPUT);
      pinMode(cfg.foto_dl, INPUT);

      EEPROM.get(cfg.eeprom_a_corr_foto_ur, corr_ur);
      EEPROM.get(cfg.eeprom_a_corr_foto_ul, corr_ul);
      EEPROM.get(cfg.eeprom_a_corr_foto_dr, corr_dr);
      EEPROM.get(cfg.eeprom_a_corr_foto_dl, corr_dl);

      if (corr_ur < 0 || corr_ur > 1023) corr_ur = 0;
      if (corr_ul < 0 || corr_ul > 1023) corr_ul = 0;
      if (corr_dr < 0 || corr_dr > 1023) corr_dr = 0;
      if (corr_dl < 0 || corr_dl > 1023) corr_dl = 0;

      sample();
    }

    void sample() {
      v_ur = readAvg(cfg.foto_ur) + corr_ur;
      v_ul = readAvg(cfg.foto_ul) + corr_ul;
      v_dr = readAvg(cfg.foto_dr) + corr_dr;
      v_dl = readAvg(cfg.foto_dl) + corr_dl;
    }

    int getUD()    { return (v_ul + v_ur) - (v_dl + v_dr); }
    int getLR()    { return (v_ul + v_dl) - (v_ur + v_dr); }
    int getTotal() { return v_ul + v_ur + v_dl + v_dr; }

    void setZerroLevel() {
      int r_ur = readAvg(cfg.foto_ur);
      int r_ul = readAvg(cfg.foto_ul);
      int r_dr = readAvg(cfg.foto_dr);
      int r_dl = readAvg(cfg.foto_dl);

      int maxVal = max(r_ur, max(r_ul, max(r_dr, r_dl)));

      corr_ur = maxVal - r_ur;
      corr_ul = maxVal - r_ul;
      corr_dr = maxVal - r_dr;
      corr_dl = maxVal - r_dl;

      EEPROM.put(cfg.eeprom_a_corr_foto_ur, corr_ur);
      EEPROM.put(cfg.eeprom_a_corr_foto_ul, corr_ul);
      EEPROM.put(cfg.eeprom_a_corr_foto_dr, corr_dr);
      EEPROM.put(cfg.eeprom_a_corr_foto_dl, corr_dl);

      sample();
    }
};

/** Клас ватметра INA219 + підрахунок Wh **/
class c_watmetter {
  private:
    Adafruit_INA219 ina219;
    bool ready = false;
    unsigned long lastEnergyMicros = 0;

    unsigned long whole_mWs = 0;
    float frac_mWs = 0.0f;

    unsigned long day_whole_mWs = 0;
    float day_frac_mWs = 0.0f;

    static void addEnergy(unsigned long &whole, float &frac, float e_mWs) {
      frac += e_mWs;
      if (frac >= 1.0f) {
        unsigned long w = (unsigned long)frac;
        whole += w;
        frac -= (float)w;
      }
    }

    float shunt_mV = 0.0f;
    float bus_V = 0.0f;
    float current_mA = 0.0f;

  public:
    void setup() {
      if (!ina219.begin()) {
        Serial.println(F("Failed to find INA219 chip"));
        ready = false;
        return;
      }
      ready = true;
      lastEnergyMicros = micros();
      Serial.println(F("INA219 is ready"));
    }

    bool isReady() { return ready; }

    void update() {
      if (!ready) return;

      shunt_mV   = ina219.getShuntVoltage_mV();
      bus_V      = ina219.getBusVoltage_V();
      current_mA = ina219.getCurrent_mA();

      unsigned long now = micros();
      unsigned long dt_us = now - lastEnergyMicros;
      lastEnergyMicros = now;

      if (dt_us == 0 || dt_us > 10000000UL) return;

      float e_mWs = getPower_mW() * ((float)dt_us / 1000000.0f);
      addEnergy(whole_mWs, frac_mWs, e_mWs);
      addEnergy(day_whole_mWs, day_frac_mWs, e_mWs);
    }

    float getShuntVoltage_mV() { return shunt_mV; }
    float getBusVoltage_V()    { return bus_V; }
    float getCurrent_mA()      { return current_mA; }
    float getLoadvoltage_V() { return bus_V + shunt_mV / 1000.0f; }

    float getPower_mW() {
      float p = getLoadvoltage_V() * current_mA;
      return (p > 0.0f) ? p : 0.0f;
    }

    float getEnergy_mWh() {
      return ((float)whole_mWs / 3600.0f) + (frac_mWs / 3600.0f);
    }

    float getEnergy_Wh() {
      return ((float)whole_mWs / 3600000.0f) + (frac_mWs / 3600000.0f);
    }

    float getDayEnergy_Wh() {
      return ((float)day_whole_mWs / 3600000.0f) + (day_frac_mWs / 3600000.0f);
    }

    void resetDay() {
      day_whole_mWs = 0;
      day_frac_mWs = 0.0f;
    }

    void resetEnergy() {
      whole_mWs = 0;
      frac_mWs = 0.0f;
      resetDay();
      lastEnergyMicros = micros();
    }
};

/** Годинник DS3231 (I2C, адреса 0x68) **/
struct s_datetime {
  uint8_t yy, mo, dd, hh, mi, ss;
};

class c_rtc {
  private:
    static const uint8_t ADDR = 0x68;
    bool ready = false;
    bool lost = false;

    static uint8_t bcd2bin(uint8_t v) { return v - 6 * (v >> 4); }
    static uint8_t bin2bcd(uint8_t v) { return v + 6 * (v / 10); }

    bool readRegs(uint8_t reg, uint8_t* buf, uint8_t n) {
      Wire.beginTransmission(ADDR);
      Wire.write(reg);
      if (Wire.endTransmission() != 0) return false;
      if (Wire.requestFrom(ADDR, n) != n) return false;
      for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
      return true;
    }

    bool readStatusLost() {
      uint8_t s;
      if (!readRegs(0x0F, &s, 1)) return false;
      return (s & 0x80) != 0;
    }

  public:
    void setup() {
      Wire.beginTransmission(ADDR);
      ready = (Wire.endTransmission() == 0);
      if (!ready) {
        Serial.println(F("Failed to find DS3231"));
        return;
      }
      lost = readStatusLost();
      Serial.println(F("DS3231 is ready"));
      if (lost) Serial.println(F("RTC lost power: set time ('s' or 'T')"));
    }

    bool isReady() { return ready; }
    bool isLost()  { return lost; }

    bool getTime(s_datetime &t) {
      if (!ready) return false;
      uint8_t b[7];
      if (!readRegs(0x00, b, 7)) return false;
      t.ss = bcd2bin(b[0] & 0x7F);
      t.mi = bcd2bin(b[1] & 0x7F);
      t.hh = bcd2bin(b[2] & 0x3F);
      t.dd = bcd2bin(b[4] & 0x3F);
      t.mo = bcd2bin(b[5] & 0x1F);
      t.yy = bcd2bin(b[6]);
      return true;
    }

    bool setTime(const s_datetime &t) {
      if (!ready) return false;
      if (t.mo < 1 || t.mo > 12 || t.dd < 1 || t.dd > 31 || t.hh > 23 || t.mi > 59 || t.ss > 59 || t.yy > 99) {
        return false;
      }
      Wire.beginTransmission(ADDR);
      Wire.write((uint8_t)0x00);
      Wire.write(bin2bcd(t.ss));
      Wire.write(bin2bcd(t.mi));
      Wire.write(bin2bcd(t.hh));
      Wire.write((uint8_t)1);
      Wire.write(bin2bcd(t.dd));
      Wire.write(bin2bcd(t.mo));
      Wire.write(bin2bcd(t.yy));
      if (Wire.endTransmission() != 0) return false;

      uint8_t s;
      if (!readRegs(0x0F, &s, 1)) return false;
      Wire.beginTransmission(ADDR);
      Wire.write((uint8_t)0x0F);
      Wire.write((uint8_t)(s & ~0x80));
      if (Wire.endTransmission() != 0) return false;
      lost = false;
      return true;
    }

    bool setFromCompileTime() {
      static const char mon[] PROGMEM = "JanFebMarAprMayJunJulAugSepOctNovDec";
      s_datetime t;
      t.mo = 0;
      for (uint8_t i = 0; i < 12; i++) {
        if (strncmp_P(__DATE__, mon + 3 * i, 3) == 0) { t.mo = i + 1; break; }
      }
      t.dd = atoi(__DATE__ + 4);
      t.yy = atoi(__DATE__ + 7) - 2000;
      t.hh = atoi(__TIME__);
      t.mi = atoi(__TIME__ + 3);
      t.ss = atoi(__TIME__ + 6);
      return setTime(t);
    }

    bool getTemperature(float &c) {
      if (!ready) return false;
      uint8_t b[2];
      if (!readRegs(0x11, b, 2)) return false;
      c = (int8_t)b[0] + (b[1] >> 6) * 0.25f;
      return true;
    }
};

////////////////
c_kinemat podves;
c_foto foto;
c_watmetter watSensor;
c_rtc rtc;

int i_lr_speed = 0;
int i_ud_speed = 0;

int raw_lr = 0;
int raw_ud = 0;
int total_light = 0;

bool isMovingPulse = false;
unsigned long moveStateTimer = 0;

unsigned int pulseCount = 0;
bool lockout = false;
unsigned long lockoutStart = 0;

// 0 = ALIGN(сонце захоплено)
// 1 = TRACK(рух в бік сонця)
// 2 = DARK(не достатнє освітлення)
// 3 = LOCK(блокування ходу на 60сек коли зроблено 150 кроків мотора а значення сенсора не змінилося)
// 4 = NIGHT(нічний режим - по розкладу)
byte trk_state = 0;

s_datetime g_dt;
bool g_dt_ok = false;
bool isNight = false;
byte lastDay = 0;
bool lastDayValid = false;
unsigned long lastClockMs = 0;

const __FlashStringHelper* ui_msg_f = NULL;
unsigned long ui_msg_until = 0;
void showMsg(const __FlashStringHelper* m) {
  ui_msg_f = m;
  ui_msg_until = millis() + 2000UL;
}

unsigned long lastPrintTime = 0;

/** Клас дисплея ST7789**/
#define GRAPH_W 160
#define GRAPH_H 120
#define GRAPH_X 36
#define GRAPH_P_Y 104

const uint16_t C_BG  = 0x0000;
const uint16_t C_FG  = 0xFFFF;
const uint16_t C_DIM = 0x7BEF;
const uint16_t C_U   = 0xFFE0;
const uint16_t C_I   = 0x07FF;
const uint16_t C_P   = 0xFD20;
const uint16_t C_E   = 0x07E0;

Arduino_ST7789 tft = Arduino_ST7789(TFT_DC, TFT_RST);

class c_ui {
  private:
    uint16_t hist_p[GRAPH_W];
    bool dirty = false;
    unsigned long lastSample = 0;
    unsigned long lastText = 0;

    char p_u[9], p_i[9], p_p[9], p_e[10], p_l1[26], p_l2[28], p_st[6], p_max[7], p_dt[18], p_tp[10], p_axis[30];

    void field(int x, int y, uint8_t size, uint16_t color, const char* now, char* prev) {
      tft.setTextSize(size);
      tft.setTextColor(color, C_BG);
      for (byte i = 0; now[i]; i++) {
        if (now[i] != prev[i]) {
          tft.setCursor(x + i * 6 * size, y);
          tft.print(now[i]);
          prev[i] = now[i];
        }
      }
    }

    void drawColumn(int x, int y, int hb, uint16_t color) {
      if (hb < GRAPH_H) tft.fillRect(x, y, 1, GRAPH_H - hb, C_BG);
      if (hb > 0)       tft.fillRect(x, y + GRAPH_H - hb, 1, hb, color);
    }

    void drawTimeTicks4h() {
      char ax[30];
      if (g_dt_ok) {
        snprintf_P(ax, sizeof(ax), PSTR("00  04  08  12  16  20"));
      } else {
        snprintf_P(ax, sizeof(ax), PSTR("-20h -16h -12h -8h -4h"));
      }
      field(GRAPH_X, GRAPH_P_Y + GRAPH_H + 4, 1, C_DIM, ax, p_axis);

      for (byte i = 1; i < 6; i++) {
        int tx = GRAPH_X + ((int)i * (GRAPH_W - 1)) / 6;
        tft.drawFastVLine(tx, GRAPH_P_Y, GRAPH_H, 0x2104);
      }
    }

    void drawText() {
      char t[9];
      char b[32];

      if (!rtc.isReady()) {
        strcpy_P(b, PSTR("NO RTC           "));
      } else if (rtc.isLost()) {
        strcpy_P(b, PSTR("RTC: SET TIME    "));
      } else if (g_dt_ok) {
        snprintf(b, sizeof(b), "%02d.%02d.%02d %02d:%02d:%02d",
                 (int)g_dt.dd, (int)g_dt.mo, (int)g_dt.yy, (int)g_dt.hh, (int)g_dt.mi, (int)g_dt.ss);
      } else {
        strcpy_P(b, PSTR("RTC read error   "));
      }
      field(4, 4, 1, C_FG, b, p_dt);

      float tc;
      uint16_t tcol = C_DIM;
      if (ui_msg_f != NULL && (long)(ui_msg_until - millis()) > 0) {
        snprintf_P(b, sizeof(b), PSTR("%-9S"), ui_msg_f);
        tcol = C_U;
      } else if (rtc.isReady() && rtc.getTemperature(tc)) {
        dtostrf(tc, 4, 1, t);
        snprintf_P(b, sizeof(b), PSTR("%sC    "), t);
      } else {
        strcpy_P(b, PSTR("         "));
      }
      field(124, 4, 1, tcol, b, p_tp);

      dtostrf(watSensor.getLoadvoltage_V(), 6, 2, t);
      snprintf_P(b, sizeof(b), PSTR("U%sV"), t);
      field(4, 22, 2, C_U, b, p_u);

      snprintf_P(b, sizeof(b), PSTR("I%5dmA"), (int)watSensor.getCurrent_mA());
      field(124, 22, 2, C_I, b, p_i);

      snprintf_P(b, sizeof(b), PSTR("P%5ldmW"), (long)watSensor.getPower_mW());
      field(4, 44, 2, C_P, b, p_p);

      dtostrf(watSensor.getDayEnergy_Wh(), 6, 3, t);
      snprintf_P(b, sizeof(b), PSTR("E%sWh"), t);
      field(124, 44, 2, C_E, b, p_e);

      snprintf_P(b, sizeof(b), PSTR("L%5d UD%+5d LR%+5d"), total_light, raw_ud, raw_lr);
      field(4, 70, 1, C_DIM, b, p_l1);

      snprintf_P(b, sizeof(b), PSTR("P%4u/%-3u L%+4d R%+4d"), pulseCount, cfg.max_pulses,
                 podves.getLeftPwm(), podves.getRightPwm());
      field(4, 80, 1, C_DIM, b, p_l2);

      const __FlashStringHelper* fname = F("ALIGN");
      uint16_t col = 0x07FF;
      if (trk_state == 1)      { fname = F("TRACK"); col = 0x07E0; }
      else if (trk_state == 2) { fname = F("DARK "); col = 0x867F; }
      else if (trk_state == 3) { fname = F("LOCK "); col = 0xF800; }
      else if (trk_state == 4) { fname = F("NIGHT"); col = 0xF81F; }
      snprintf_P(b, sizeof(b), PSTR("%-5S"), fname);
      field(200, 4, 1, col, b, p_st);
    }

    void drawGraphs() {
      uint16_t peak = 0;
      for (int i = 0; i < GRAPH_W; i++) if (hist_p[i] > peak) peak = hist_p[i];
      uint32_t m = 10;
      byte k = 0;
      while (m < peak) {
        if (k == 1) m = m * 5 / 2; else m = m * 2;
        k = (k + 1) % 3;
      }

      char b[8];
      snprintf_P(b, sizeof(b), PSTR("%5lu"), (unsigned long)m);
      field(0, GRAPH_P_Y, 1, C_DIM, b, p_max);

      for (int i = 0; i < GRAPH_W; i++) {
        uint32_t hb = (uint32_t)hist_p[i] * GRAPH_H / m;
        if (hb > GRAPH_H) hb = GRAPH_H;
        drawColumn(GRAPH_X + i, GRAPH_P_Y, (int)hb, C_P);
      }

      drawTimeTicks4h();
    }

    void addSample() {
      memmove(hist_p, hist_p + 1, (GRAPH_W - 1) * sizeof(uint16_t));
      float p = watSensor.getPower_mW();
      hist_p[GRAPH_W - 1] = (p > 65535.0f) ? 65535 : (uint16_t)p;
      dirty = true;
    }

  public:
    void setup() {
      pinMode(10, OUTPUT);
      tft.init(SCR_WD, SCR_HT);
      tft.fillScreen(C_BG);

      tft.setTextSize(1);
      tft.fillRect(0, 15, SCR_WD, 1, C_DIM);

      tft.setTextColor(C_DIM, C_BG);
      tft.setCursor(GRAPH_X, GRAPH_P_Y - 10);
      tft.print(F("POWER, mW"));
      tft.setCursor(24, GRAPH_P_Y + GRAPH_H - 8);
      tft.print(F("0"));
      tft.drawRect(GRAPH_X - 1, GRAPH_P_Y - 1, GRAPH_W + 2, GRAPH_H + 2, C_DIM);

      drawTimeTicks4h();

      lastSample = millis();
      lastText = millis();
      dirty = true;
    }

    void update(unsigned long now, bool canDraw) {
      if (now - lastSample >= cfg.graph_interval_ms) {
        lastSample = now;
        addSample();
      }
      if (!canDraw) return;

      if (now - lastText >= cfg.text_interval_ms) {
        lastText = now;
        drawText();
      }
      if (dirty) {
        dirty = false;
        drawGraphs();
      }
    }
};

c_ui ui;

void updateClock(unsigned long now) {
  if (now - lastClockMs < 1000) return;
  lastClockMs = now;

  g_dt_ok = false;
  if (!rtc.isReady() || rtc.isLost()) {
    isNight = false;
    lastDayValid = false;
    return;
  }
  if (!rtc.getTime(g_dt)) return;
  g_dt_ok = true;

  if (lastDayValid && g_dt.dd != lastDay) {
    Serial.print(F(">> New day, yesterday: "));
    Serial.print(watSensor.getDayEnergy_Wh(), 4);
    Serial.println(F(" Wh"));
    watSensor.resetDay();
  }
  lastDay = g_dt.dd;
  lastDayValid = true;

  if (cfg.night_enabled) {
    byte sh = cfg.night_start_h;
    byte eh = cfg.night_end_h;

    if (g_dt.mo >= 1 && g_dt.mo <= 12) {
      byte idx = g_dt.mo - 1;
      if (cfg.night_month_start[idx] != 255 && cfg.night_month_end[idx] != 255) {
        sh = cfg.night_month_start[idx];
        eh = cfg.night_month_end[idx];
      }
    }

    if (sh != eh && sh < 24 && eh < 24) {
      byte h = g_dt.hh;
      if (sh < eh) {
        isNight = (h >= sh && h < eh);
      } else {
        isNight = (h >= sh || h < eh);
      }
    } else {
      isNight = false;
    }
  } else {
    isNight = false;
  }
}

int applyDeadbandAndScale(int diff) {
  if (abs(diff) < cfg.deadband) {
    return 0;
  }
  return constrain((int)(diff * cfg.speed_gain), -255, 255);
}

class c_button {
  private:
    byte pin = 0;
    bool pressed = false;
    bool longFired = false;
    unsigned long t0 = 0;

  public:
    void setup(byte p) {
      pin = p;
      pinMode(pin, INPUT_PULLUP);
    }

    byte poll(unsigned long now) {
      bool down = (digitalRead(pin) == LOW);
      if (down && !pressed) {
        pressed = true;
        longFired = false;
        t0 = now;
        return 0;
      }
      if (down && pressed) {
        if (!longFired && now - t0 >= cfg.long_press_ms) {
          longFired = true;
          return 2;
        }
        return 0;
      }
      if (!down && pressed) {
        pressed = false;
        if (!longFired && now - t0 >= 30) return 1;
      }
      return 0;
    }
};

c_button btnCal;
c_button btnMode;

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(300);
  unsigned long t0 = millis();
  while (!Serial && millis() - t0 < 2000) {
    delay(1);
  }
  Serial.println(F("Solar tracker v1.6.2"));
  Serial.println(F(" - Loading..."));

  btnCal.setup(cfg.key_calibration);
  btnMode.setup(cfg.key_mode);

  podves.setup();
  foto.setup();
  watSensor.setup();
  rtc.setup();
  ui.setup();

  moveStateTimer = millis();
  lastPrintTime = millis();

  Serial.println(F(" - run loop"));
  Serial.println(F("Cmds: c=cal, r=reset Wh, n=night, s=compile time, TYYMMDDhhmmss"));
}

void doCalibration() {
  podves.stop();
  isMovingPulse = false;
  i_lr_speed = 0;
  i_ud_speed = 0;
  delay(300);
  watSensor.update();
  foto.setZerroLevel();
  Serial.println(F(">> Calibration saved to EEPROM!"));
}

void toggleNight() {
  cfg.night_enabled = !cfg.night_enabled;
  if (!cfg.night_enabled) isNight = false;
  showMsg(cfg.night_enabled ? F("NIGHT ON ") : F("NIGHT OFF"));
  Serial.println(cfg.night_enabled ? F(">> Night mode ON") : F(">> Night mode OFF"));
}

void resetCounters() {
  watSensor.resetEnergy();
  showMsg(F("WH RESET "));
  Serial.println(F(">> Energy counters (total + today) reset!"));
}

static uint8_t d2(const char* p) {
  return (p[0] - '0') * 10 + (p[1] - '0');
}

void handleSerialCommands() {
  while (Serial.available() > 0) {
    char ch = Serial.read();
    if (ch == '\r' || ch == '\n' || ch == ' ') continue;

    if (ch == 'c' || ch == 'C') {
      doCalibration();
      moveStateTimer = millis();
    } else if (ch == 'r' || ch == 'R') {
      resetCounters();
    } else if (ch == 'n' || ch == 'N') {
      toggleNight();
    } else if (ch == 's' || ch == 'S') {
      if (rtc.setFromCompileTime()) Serial.println(F(">> RTC set to compile time"));
      else Serial.println(F(">> RTC error"));
    } else if (ch == 't' || ch == 'T') {
      char b[12];
      byte got = 0;
      unsigned long waitStart = millis();
      while (got < 12 && (millis() - waitStart) < 500UL) {
        if (Serial.available() > 0) {
          char c = Serial.read();
          if (c == ' ' || c == '\r' || c == '\n') {
            if (got > 0) break;
            continue;
          }
          b[got++] = c;
        }
      }

      bool ok = (got == 12);
      for (byte i = 0; ok && i < 12; i++) {
        if (b[i] < '0' || b[i] > '9') ok = false;
      }
      if (ok) {
        s_datetime t;
        t.yy = d2(b);      t.mo = d2(b + 2); t.dd = d2(b + 4);
        t.hh = d2(b + 6);  t.mi = d2(b + 8); t.ss = d2(b + 10);
        ok = rtc.setTime(t);
      }
      Serial.println(ok ? F(">> RTC time set") : F(">> Use T+YYMMDDhhmmss"));
    }
  }
}

void handleButtons() {
  unsigned long t = millis();

  if (btnCal.poll(t) == 2) {
    doCalibration();
    showMsg(F("CAL OK   "));
    moveStateTimer = millis();
  }

  byte m = btnMode.poll(t);
  if (m == 1) toggleNight();
  else if (m == 2) resetCounters();
}

void loop() {
  watSensor.update();
  handleSerialCommands();
  handleButtons();

  unsigned long now = millis();
  updateClock(now);

  if (lockout) {
    trk_state = 3;
    podves.stop();
    isMovingPulse = false;
    i_lr_speed = 0;
    i_ud_speed = 0;
    if (now - lockoutStart >= cfg.lockout_ms) {
      lockout = false;
      pulseCount = 0;
      moveStateTimer = now;
      Serial.println(F(">> Lockout finished"));
    }
  } else if (isMovingPulse) {
    if (now - moveStateTimer >= cfg.move_pulse_ms) {
      isMovingPulse = false;
      moveStateTimer = now;
      i_lr_speed = 0;
      i_ud_speed = 0;
      podves.stop();
    }
  } else if (now - moveStateTimer >= cfg.pause_ms) {
    moveStateTimer = now;

    foto.sample();
    raw_lr = foto.getLR();
    raw_ud = foto.getUD();
    total_light = foto.getTotal();

    int target_lr = applyDeadbandAndScale(raw_lr);
    int target_ud = applyDeadbandAndScale(raw_ud);

    if (isNight) {
      trk_state = 4;
      pulseCount = 0;
      i_lr_speed = 0;
      i_ud_speed = 0;
      podves.stop();
    } else if (total_light < cfg.min_total_light) {
      trk_state = 2;
      pulseCount = 0;
      i_lr_speed = 0;
      i_ud_speed = 0;
      podves.stop();
    } else if (target_lr == 0 && target_ud == 0) {
      trk_state = 0;
      pulseCount = 0;
      i_lr_speed = 0;
      i_ud_speed = 0;
      podves.stop();
    } else if (pulseCount >= cfg.max_pulses) {
      lockout = true;
      lockoutStart = now;
      trk_state = 3;
      podves.stop();
      Serial.println(F(">> Motion limit reached, lockout"));
    } else {
      trk_state = 1;
      pulseCount++;
      isMovingPulse = true;
      i_lr_speed = target_lr;
      i_ud_speed = target_ud;
      podves.setSpeed(i_lr_speed, i_ud_speed);
    }
  }

  if (now - lastPrintTime >= 500) {
    lastPrintTime = now;

    Serial.print(F("UD:")); Serial.print(raw_ud);
    Serial.print(F(" (")); Serial.print(i_ud_speed); Serial.print(F(") "));
    Serial.print(F("LR:")); Serial.print(raw_lr);
    Serial.print(F(" (")); Serial.print(i_lr_speed); Serial.print(F(") "));
    Serial.print(F("L:")); Serial.println(total_light);

    Serial.print(F("PWM L:")); Serial.print(podves.getLeftPwm());
    Serial.print(F(" R:")); Serial.print(podves.getRightPwm());
    Serial.print(F(" pul:")); Serial.print(pulseCount);
    if (lockout) Serial.print(F(" LOCK"));
    Serial.println();

    if (watSensor.isReady()) {
      Serial.print(F("U:")); Serial.print(watSensor.getLoadvoltage_V(), 2); Serial.print(F("V "));
      Serial.print(F("I:")); Serial.print(watSensor.getCurrent_mA(), 1); Serial.print(F("mA "));
      Serial.print(F("P:")); Serial.print(watSensor.getPower_mW(), 1); Serial.println(F("mW"));

      Serial.print(F("E:")); Serial.print(watSensor.getEnergy_Wh(), 5);
      Serial.print(F("Wh (")); Serial.print(watSensor.getEnergy_mWh(), 1); Serial.println(F("mWh)"));
      Serial.print(F("Day:")); Serial.print(watSensor.getDayEnergy_Wh(), 4);
      Serial.print(F("Wh night:")); Serial.println(isNight ? F("1") : F("0"));
    }
    Serial.println(F("------------------------"));
  }

  ui.update(now, !isMovingPulse);
}
