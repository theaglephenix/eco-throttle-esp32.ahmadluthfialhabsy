#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <math.h>
#include <stdio.h>

// ============================================================================
// KONFIGURASI PIN PERANGKAT KERAS (ESP32 DevKit)
// ============================================================================
constexpr uint8_t PIN_THROTTLE_ADC = 34; // ADC1_CH6 (input-only, aman & stabil)
constexpr uint8_t PIN_BUZZER       = 23; // Output PWM/tone untuk buzzer
constexpr uint8_t PIN_I2C_SDA      = 21; // Jalur data I2C default ESP32
constexpr uint8_t PIN_I2C_SCL      = 22; // Jalur clock I2C default ESP32

// ============================================================================
// KONFIGURASI LAYAR OLED SSD1306 (128x64 I2C)
// ============================================================================
constexpr uint8_t  OLED_WIDTH          = 128;
constexpr uint8_t  OLED_HEIGHT         = 64;
constexpr int8_t   OLED_RESET_PIN      = -1;
constexpr uint8_t  OLED_I2C_ADDRESS    = 0x3C;

// Tata letak piksel OLED (terbagi 4 zona agar rapi dan tidak tumpang tindih)
constexpr uint8_t  OLED_TEXT_SIZE_SMALL      = 1;
constexpr uint8_t  OLED_TEXT_SIZE_LARGE      = 2;
constexpr int16_t  BANNER_HEIGHT             = 15;
constexpr int16_t  BANNER_TEXT_X             = 0;
constexpr int16_t  BANNER_TEXT_Y             = 3;
constexpr int16_t  NORMAL_STATUS_X           = 86;
constexpr int16_t  ALERT_TEXT_X              = 16;
constexpr int16_t  ALERT_TEXT_Y              = 4;
constexpr int16_t  LABEL_Y                   = 16;
constexpr int16_t  VALUE_Y                   = 25;
constexpr int16_t  THROTTLE_TEXT_X           = 0;
constexpr int16_t  CURRENT_NUM_X             = 58;
constexpr int16_t  CURRENT_UNIT_X            = 110;
constexpr uint8_t  TELEMETRY_BUF_SIZE        = 8;
constexpr int16_t  BAR_X                     = 0;
constexpr int16_t  BAR_Y                     = 44;
constexpr int16_t  BAR_WIDTH                 = 128;
constexpr int16_t  BAR_HEIGHT                = 7;
constexpr int16_t  BAR_PADDING               = 2;
constexpr int16_t  BAR_THRESHOLD_TICK_H      = 2;
constexpr int16_t  GRAPH_LABEL_X             = 0;
constexpr int16_t  GRAPH_LABEL_Y             = 55;
constexpr int16_t  GRAPH_X                   = 26;
constexpr int16_t  GRAPH_Y                   = 53;
constexpr int16_t  GRAPH_WIDTH               = 102;
constexpr int16_t  GRAPH_HEIGHT              = 11;
constexpr int16_t  GRAPH_BOTTOM_MARGIN       = 2; // Jarak dari tepi bawah bingkai grafik
constexpr int16_t  GRAPH_VERTICAL_MARGIN     = 3; // Total margin atas-bawah di dalam bingkai
constexpr int16_t  GRAPH_DASH_STEP_PX        = 4; // Jarak piksel garis putus-putus ambang 25 A
constexpr uint8_t  GRAPH_CAPACITY            = 100; // Jumlah titik riwayat di dalam bingkai grafik

// ============================================================================
// KONFIGURASI PEMBACAAN THROTTLE (ADC 12-BIT & FILTER)
// ============================================================================
constexpr uint8_t  ADC_RESOLUTION_BITS = 12;
constexpr int      ADC_MIN_VALUE       = 0;
constexpr int      ADC_MAX_VALUE       = 4095;
constexpr int      ADC_DEADZONE_LOW    = 120;  // ~3% bawah: memastikan 0% mudah dicapai
constexpr int      ADC_DEADZONE_HIGH   = 3975; // ~3% atas: memastikan 100% mudah dicapai
constexpr uint8_t  ADC_FILTER_SAMPLES  = 8;    // Ukuran jendela moving average
constexpr float    THROTTLE_MIN_PCT    = 0.0f;
constexpr float    THROTTLE_MAX_PCT    = 100.0f;

// ============================================================================
// KONFIGURASI MODEL ARUS BATERAI & PROTEKSI OVER CURRENT
// ============================================================================
constexpr float    MIN_CURRENT_A            = 0.0f;
constexpr float    MAX_CURRENT_A            = 30.0f; // Arus puncak saat throttle 100%
constexpr float    OVER_CURRENT_ON_A        = 25.0f; // Ambang alarm aktif (> 25 A)
constexpr float    OVER_CURRENT_OFF_A       = 22.0f; // Ambang alarm mati (< 22 A)
constexpr float    CURRENT_LAG_ALPHA        = 0.08f; // Faktor inersia motor per langkah update
constexpr float    CURRENT_ZERO_SNAP_A      = 0.05f; // Snap ke 0.0 A saat throttle 0% dan arus hampir habis
constexpr float    CURRENT_TARGET_SNAP_A    = 0.03f; // Snap ke target saat perbedaan sudah sangat kecil
constexpr uint8_t  CURRENT_DECIMAL_PLACES   = 1;     // Jumlah angka di belakang koma untuk arus

// ============================================================================
// KONFIGURASI BUZZER & PENJADWALAN NON-BLOCKING (millis)
// ============================================================================
constexpr unsigned int BUZZER_FREQ_HZ            = 2000; // Frekuensi nada buzzer (2 kHz)
constexpr unsigned long THROTTLE_INTERVAL_MS     = 20;   // Sampling ADC tiap 20 ms
constexpr unsigned long CURRENT_INTERVAL_MS      = 50;   // Update simulasi arus tiap 50 ms
constexpr unsigned long OLED_INTERVAL_MS         = 100;  // Refresh layar OLED tiap 100 ms (10 FPS)
constexpr unsigned long BANNER_BLINK_INTERVAL_MS = 300;  // Kedipan banner OVER CURRENT
constexpr unsigned long BUZZER_ON_DURATION_MS    = 200;  // Durasi bunyi beep
constexpr unsigned long BUZZER_OFF_DURATION_MS   = 200;  // Durasi jeda beep
constexpr unsigned long HISTORY_INTERVAL_MS      = 250;  // Interval perekaman grafik arus
constexpr unsigned long SERIAL_CSV_INTERVAL_MS   = 250;  // Interval kirim telemetry CSV
constexpr unsigned long SERIAL_BAUD_RATE         = 115200;
constexpr bool          SERIAL_INCLUDE_ADC       = true; // Ubah ke false jika ingin CSV 4 kolom murni (waktu,throttle,arus,status)

// ============================================================================
// OBJEK & VARIABEL STATUS SISTEM
// ============================================================================
Adafruit_SSD1306 display(OLED_WIDTH, OLED_HEIGHT, &Wire, OLED_RESET_PIN);
bool oledReady = false;

// Buffer Moving Average ADC
int   adcBuffer[ADC_FILTER_SAMPLES] = {0};
uint8_t adcBufferIndex = 0;
long  adcBufferSum     = 0;

// Status throttle, arus, dan proteksi
int   lastRawAdc        = 0;
float throttlePercent   = 0.0f;
float simulatedCurrentA = 0.0f;
bool  overCurrentActive = false;

// Status kedipan banner & buzzer
bool bannerInverted     = false;
bool buzzerToneActive   = false;
bool buzzerPhaseOn      = false;

// Buffer riwayat arus (bonus indikator grafik OLED)
float   currentHistory[GRAPH_CAPACITY] = {0.0f};
uint8_t historyCount = 0;

// Penanda waktu millis() untuk tiap tugas
unsigned long lastThrottleMs = 0;
unsigned long lastCurrentMs  = 0;
unsigned long lastOledMs     = 0;
unsigned long lastBlinkMs    = 0;
unsigned long lastBuzzerMs   = 0;
unsigned long lastHistoryMs  = 0;
unsigned long lastSerialMs   = 0;

// ============================================================================
// FUNGSI INISIALISASI & PENGOLAHAN THROTTLE
// ============================================================================

/**
 * Mengisi awal buffer moving average dengan pembacaan ADC aktual saat boot
 * agar nilai awal langsung stabil dan tidak merangkak dari nol.
 */
void initAdcFilter() {
  int initialReading = constrain(analogRead(PIN_THROTTLE_ADC), ADC_MIN_VALUE, ADC_MAX_VALUE);
  lastRawAdc = initialReading;
  adcBufferSum = 0;
  for (uint8_t i = 0; i < ADC_FILTER_SAMPLES; i++) {
    adcBuffer[i] = initialReading;
    adcBufferSum += initialReading;
  }
  adcBufferIndex = 0;
}

/**
 * Membaca sampel ADC baru dan mengembalikan nilai rata-rata bergerak.
 */
float readFilteredAdc() {
  int rawAdc = constrain(analogRead(PIN_THROTTLE_ADC), ADC_MIN_VALUE, ADC_MAX_VALUE);
  lastRawAdc = rawAdc;

  // Kurangi sampel tertua lalu tambahkan sampel terbaru (O(1))
  adcBufferSum -= adcBuffer[adcBufferIndex];
  adcBuffer[adcBufferIndex] = rawAdc;
  adcBufferSum += rawAdc;
  adcBufferIndex = (adcBufferIndex + 1) % ADC_FILTER_SAMPLES;

  return static_cast<float>(adcBufferSum) / static_cast<float>(ADC_FILTER_SAMPLES);
}

/**
 * Mengonversi nilai ADC terfilter (0..4095) menjadi persentase throttle (0..100%)
 * dengan deadzone di ujung bawah dan atas.
 */
float computeThrottlePercent(float filteredAdc) {
  if (filteredAdc <= static_cast<float>(ADC_DEADZONE_LOW)) {
    return THROTTLE_MIN_PCT;
  }
  if (filteredAdc >= static_cast<float>(ADC_DEADZONE_HIGH)) {
    return THROTTLE_MAX_PCT;
  }

  float span = static_cast<float>(ADC_DEADZONE_HIGH - ADC_DEADZONE_LOW);
  float normalized = (filteredAdc - static_cast<float>(ADC_DEADZONE_LOW)) / span;
  return normalized * THROTTLE_MAX_PCT;
}

void updateThrottle(unsigned long nowMs) {
  // Pengurangan unsigned (nowMs - lastThrottleMs) tetap aman saat millis() overflow
  if (nowMs - lastThrottleMs < THROTTLE_INTERVAL_MS) {
    return;
  }
  lastThrottleMs = nowMs;

  float filteredAdc = readFilteredAdc();
  throttlePercent = computeThrottlePercent(filteredAdc);
}

// ============================================================================
// FUNGSI SIMULASI ARUS BATERAI & PROTEKSI HISTERESIS
// ============================================================================

/**
 * Mensimulasikan arus baterai dari bukaan throttle secara bertahap (efek lag).
 * Model orde-1 meniru inersia motor listrik saat akselerasi dan deselerasi.
 */
void updateBatteryCurrent(unsigned long nowMs) {
  if (nowMs - lastCurrentMs < CURRENT_INTERVAL_MS) {
    return;
  }
  lastCurrentMs = nowMs;

  float targetCurrentA = (throttlePercent / THROTTLE_MAX_PCT) * MAX_CURRENT_A;
  float deltaA = targetCurrentA - simulatedCurrentA;

  if (fabsf(deltaA) <= CURRENT_TARGET_SNAP_A) {
    simulatedCurrentA = targetCurrentA;
  } else {
    simulatedCurrentA += deltaA * CURRENT_LAG_ALPHA;
  }

  // Pastikan arus benar-benar menyentuh 0.0 A saat throttle dilepas penuh
  if (throttlePercent <= THROTTLE_MIN_PCT && simulatedCurrentA < CURRENT_ZERO_SNAP_A) {
    simulatedCurrentA = MIN_CURRENT_A;
  }
}

/**
 * Mengevaluasi status over current dengan histeresis:
 * - Aktif saat arus > 25.0 A
 * - Tetap aktif di zona 22.0..25.0 A (mencegah chattering/nyala-mati berulang)
 * - Mati hanya setelah arus turun < 22.0 A
 */
void checkOverCurrentHysteresis(unsigned long nowMs) {
  if (!overCurrentActive && simulatedCurrentA > OVER_CURRENT_ON_A) {
    overCurrentActive = true;
    // Mulai siklus alarm langsung dengan bunyi dan banner menyala
    buzzerPhaseOn = true;
    bannerInverted = true;
    lastBuzzerMs = nowMs;
    lastBlinkMs = nowMs;
  } else if (overCurrentActive && simulatedCurrentA < OVER_CURRENT_OFF_A) {
    overCurrentActive = false;
    bannerInverted = false;
  }
}

// ============================================================================
// FUNGSI KONTROL BUZZER (PUTUS-PUTUS SAAT OVER CURRENT)
// ============================================================================

void setBuzzerSound(bool enabled) {
  if (enabled == buzzerToneActive) {
    return; // Hindari pemanggilan berulang tone()/noTone() jika status tidak berubah
  }

  buzzerToneActive = enabled;
  if (enabled) {
    tone(PIN_BUZZER, BUZZER_FREQ_HZ);
  } else {
    noTone(PIN_BUZZER);
  }
}

void updateBuzzerAlarm(unsigned long nowMs) {
  if (!overCurrentActive) {
    buzzerPhaseOn = false;
    setBuzzerSound(false);
    return;
  }

  unsigned long phaseDuration = buzzerPhaseOn ? BUZZER_ON_DURATION_MS : BUZZER_OFF_DURATION_MS;
  if (nowMs - lastBuzzerMs >= phaseDuration) {
    lastBuzzerMs = nowMs;
    buzzerPhaseOn = !buzzerPhaseOn;
  }

  setBuzzerSound(buzzerPhaseOn);
}

// ============================================================================
// FUNGSI GRAFIK RIWAYAT ARUS & TAMPILAN OLED
// ============================================================================

void updateCurrentHistory(unsigned long nowMs) {
  if (nowMs - lastHistoryMs < HISTORY_INTERVAL_MS) {
    return;
  }
  lastHistoryMs = nowMs;

  if (historyCount < GRAPH_CAPACITY) {
    currentHistory[historyCount++] = simulatedCurrentA;
  } else {
    for (uint8_t i = 1; i < GRAPH_CAPACITY; i++) {
      currentHistory[i - 1] = currentHistory[i];
    }
    currentHistory[GRAPH_CAPACITY - 1] = simulatedCurrentA;
  }
}

void drawHeaderBanner(unsigned long nowMs) {
  if (overCurrentActive) {
    if (nowMs - lastBlinkMs >= BANNER_BLINK_INTERVAL_MS) {
      lastBlinkMs = nowMs;
      bannerInverted = !bannerInverted;
    }

    if (bannerInverted) {
      display.fillRect(BANNER_TEXT_X, 0, OLED_WIDTH, BANNER_HEIGHT, SSD1306_WHITE);
      display.setTextColor(SSD1306_BLACK);
    } else {
      display.drawRect(BANNER_TEXT_X, 0, OLED_WIDTH, BANNER_HEIGHT, SSD1306_WHITE);
      display.setTextColor(SSD1306_WHITE);
    }
    display.setTextSize(OLED_TEXT_SIZE_SMALL);
    display.setCursor(ALERT_TEXT_X, ALERT_TEXT_Y);
    display.print(F("! OVER CURRENT !"));
    display.setTextColor(SSD1306_WHITE);
  } else {
    display.setTextSize(OLED_TEXT_SIZE_SMALL);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(BANNER_TEXT_X, BANNER_TEXT_Y);
    display.print(F("ECO-THROTTLE"));
    display.setCursor(NORMAL_STATUS_X, BANNER_TEXT_Y);
    display.print(F("NORMAL"));
    display.drawFastHLine(BANNER_TEXT_X, BANNER_HEIGHT - 1, OLED_WIDTH, SSD1306_WHITE);
  }
}

void drawTelemetryValues() {
  char throttleText[TELEMETRY_BUF_SIZE];
  char currentText[TELEMETRY_BUF_SIZE];

  int throttleRounded = static_cast<int>(lroundf(throttlePercent));
  snprintf(throttleText, sizeof(throttleText), "%d%%", throttleRounded);
  snprintf(currentText, sizeof(currentText), "%4.1f", simulatedCurrentA);

  display.setTextSize(OLED_TEXT_SIZE_SMALL);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(THROTTLE_TEXT_X, LABEL_Y);
  display.print(F("THROTTLE"));
  display.setCursor(CURRENT_NUM_X, LABEL_Y);
  display.print(F("ARUS (A)"));

  // Angka besar agar mudah dibaca pengemudi
  display.setTextSize(OLED_TEXT_SIZE_LARGE);
  display.setCursor(THROTTLE_TEXT_X, VALUE_Y);
  display.print(throttleText);

  display.setCursor(CURRENT_NUM_X, VALUE_Y);
  display.print(currentText);
  display.setCursor(CURRENT_UNIT_X, VALUE_Y);
  display.print(F("A"));
}

void drawThrottleBar() {
  display.drawRect(BAR_X, BAR_Y, BAR_WIDTH, BAR_HEIGHT, SSD1306_WHITE);

  int16_t maxFillWidth = BAR_WIDTH - (2 * BAR_PADDING);
  int16_t fillWidth = static_cast<int16_t>(
    lroundf((throttlePercent / THROTTLE_MAX_PCT) * static_cast<float>(maxFillWidth))
  );
  if (fillWidth > 0) {
    display.fillRect(
      BAR_X + BAR_PADDING,
      BAR_Y + BAR_PADDING,
      fillWidth,
      BAR_HEIGHT - (2 * BAR_PADDING),
      SSD1306_WHITE
    );
  }

  // Penanda kecil di atas bar untuk posisi batas 25 A (~83.3% throttle)
  int16_t thresholdX = BAR_X + BAR_PADDING + static_cast<int16_t>(
    lroundf((OVER_CURRENT_ON_A / MAX_CURRENT_A) * static_cast<float>(maxFillWidth))
  );
  display.drawFastVLine(thresholdX, BAR_Y - BAR_THRESHOLD_TICK_H, BAR_THRESHOLD_TICK_H, SSD1306_WHITE);
}

void drawCurrentHistoryGraph() {
  display.setTextSize(OLED_TEXT_SIZE_SMALL);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(GRAPH_LABEL_X, GRAPH_LABEL_Y);
  display.print(F("I(t)"));

  display.drawRect(GRAPH_X, GRAPH_Y, GRAPH_WIDTH, GRAPH_HEIGHT, SSD1306_WHITE);

  int16_t innerBottom = GRAPH_Y + GRAPH_HEIGHT - GRAPH_BOTTOM_MARGIN;
  int16_t innerHeight = GRAPH_HEIGHT - GRAPH_VERTICAL_MARGIN;

  // Garis referensi putus-putus pada ambang 25 A
  int16_t limitOffset = static_cast<int16_t>(
    lroundf((OVER_CURRENT_ON_A / MAX_CURRENT_A) * static_cast<float>(innerHeight))
  );
  int16_t limitY = innerBottom - limitOffset;
  for (int16_t x = GRAPH_X + 1; x < GRAPH_X + GRAPH_WIDTH - 1; x += GRAPH_DASH_STEP_PX) {
    display.drawPixel(x, limitY, SSD1306_WHITE);
  }

  // Gambar sampel riwayat berurutan dari kiri ke kanan di dalam area grafik
  for (uint8_t i = 0; i < historyCount; i++) {
    float clamped = currentHistory[i];
    if (clamped < MIN_CURRENT_A) clamped = MIN_CURRENT_A;
    if (clamped > MAX_CURRENT_A) clamped = MAX_CURRENT_A;

    int16_t barH = static_cast<int16_t>(
      lroundf((clamped / MAX_CURRENT_A) * static_cast<float>(innerHeight))
    );
    int16_t px = GRAPH_X + 1 + static_cast<int16_t>(i);
    if (barH > 0) {
      display.drawFastVLine(px, innerBottom - barH + 1, barH, SSD1306_WHITE);
    } else {
      display.drawPixel(px, innerBottom, SSD1306_WHITE);
    }
  }
}

void renderOledDisplay(unsigned long nowMs) {
  if (!oledReady || (nowMs - lastOledMs < OLED_INTERVAL_MS)) {
    return;
  }
  lastOledMs = nowMs;

  display.clearDisplay();
  drawHeaderBanner(nowMs);
  drawTelemetryValues();
  drawThrottleBar();
  drawCurrentHistoryGraph();
  display.display();
}

// ============================================================================
// FUNGSI BONUS: TELEMETRI SERIAL MONITOR FORMAT CSV
// ============================================================================

void logTelemetryCsv(unsigned long nowMs) {
  if (nowMs - lastSerialMs < SERIAL_CSV_INTERVAL_MS) {
    return;
  }
  lastSerialMs = nowMs;

  if (SERIAL_INCLUDE_ADC) {
    Serial.print(F("ADC="));
    Serial.print(lastRawAdc);
    Serial.print(',');
  }
  Serial.print(nowMs);
  Serial.print(',');
  Serial.print(static_cast<int>(lroundf(throttlePercent)));
  Serial.print(',');
  Serial.print(simulatedCurrentA, CURRENT_DECIMAL_PLACES);
  Serial.print(',');
  Serial.println(overCurrentActive ? F("OVER_CURRENT") : F("NORMAL"));
}

// ============================================================================
// SETUP & LOOP UTAMA
// ============================================================================

void setup() {
  Serial.begin(SERIAL_BAUD_RATE);

  pinMode(PIN_THROTTLE_ADC, INPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  noTone(PIN_BUZZER);

  // Konfigurasi ADC 12-bit (0..4095) dengan rentang penuh 0..3.3V
  analogReadResolution(ADC_RESOLUTION_BITS);
  analogSetPinAttenuation(PIN_THROTTLE_ADC, ADC_11db);
  initAdcFilter();

  // Inisialisasi I2C dan layar OLED SSD1306
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  oledReady = display.begin(SSD1306_SWITCHCAPVCC, OLED_I2C_ADDRESS);
  if (oledReady) {
    display.clearDisplay();
    display.display();
  } else {
    Serial.println(F("PERINGATAN: OLED SSD1306 tidak terdeteksi di alamat 0x3C."));
  }

  // Header CSV untuk Serial Monitor / pencatatan data
  if (SERIAL_INCLUDE_ADC) {
    Serial.println(F("adc_raw,waktu_ms,throttle_persen,arus_A,status"));
  } else {
    Serial.println(F("waktu_ms,throttle_persen,arus_A,status"));
  }
}

void loop() {
  unsigned long nowMs = millis();

  updateThrottle(nowMs);
  updateBatteryCurrent(nowMs);
  checkOverCurrentHysteresis(nowMs);
  updateBuzzerAlarm(nowMs);
  updateCurrentHistory(nowMs);
  renderOledDisplay(nowMs);
  logTelemetryCsv(nowMs);
}
