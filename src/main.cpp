/*
 * ============================================================================
 *  Waveshare ESP32-C6-LCD-1.47  +  MAX30102 Realtime SpO2 & Heart-Rate Monitor
 * ============================================================================
 *  Standalone offline display (no Wi-Fi, no alerts).
 *  Preserves all hardware fixes and measurement rules from baby-health-monitor:
 *   - MAX30102 on I2C (SDA=GPIO18, SCL=GPIO19, 400 kHz), polled FIFO (no INT).
 *   - 400 Hz internal / 4-sample avg = 100 Hz FIFO, LED amplitude kept at 0x3C.
 *   - Split algorithms:
 *       * Heart Rate (BPM): SparkFun checkForBeat() at 100 Hz (avoids Maxim's
 *         dicrotic-notch 2x errors), gated [40, 180], rolling avg of 8 beats.
 *       * SpO2 (%): 4:1 decimated to 25 Hz -> 100-sample (4s) sliding window
 *         (slides by 25 samples / 1s) -> Maxim ratio-of-ratios (HR ignored),
 *         gated [80, 100], median of last 5 accepted readings.
 *   - Shared SPI bus: TF-card CS (GPIO4) parked HIGH before LCD init.
 *   - Time-boxed USB-CDC wait so the board runs on wall power without a host.
 * ============================================================================
 */

#include <Arduino.h>
#include <Wire.h>
#include <lvgl.h>
#include <Arduino_GFX_Library.h>
#include "MAX30105.h"
#include "spo2_algorithm.h"
#include "heartRate.h"

// ----------------------------------------------------------------------------
//  Pin & Panel Configuration (Waveshare ESP32-C6-LCD-1.47)
// ----------------------------------------------------------------------------
#define I2C_SDA_PIN         18
#define I2C_SCL_PIN         19
#define SERIAL_BAUD         115200

#define LCD_MOSI_PIN        6
#define LCD_SCLK_PIN        7
#define LCD_CS_PIN          14
#define LCD_DC_PIN          15
#define LCD_RST_PIN         21
#define LCD_BL_PIN          22
#define LCD_BL_BRIGHTNESS   150     // PWM 0..255 (~60% backlight)
#define SD_CS_PIN           4       // Parked HIGH so TF slot never contends on SPI
#define RGB_LED_PIN         8

#define LCD_WIDTH           172
#define LCD_HEIGHT          320
#define LCD_COL_OFFSET      34      // (240 - 172) / 2
#define LCD_ROW_OFFSET      0

// ----------------------------------------------------------------------------
//  Measurement Constants & Plausibility Gates
// ----------------------------------------------------------------------------
#define FINGER_IR_THRESHOLD 50000
#define SPO2_DECIMATION     4       // 100 Hz / 4 = 25 Hz for Maxim SpO2 & PPG chart
#define SPO2_BUF_LEN        100     // 100 @ 25 Hz = 4-second window
#define SPO2_SLIDE_STEP     25      // Slide by 1 second

#define HR_MIN              40
#define HR_MAX              180
#define SPO2_MIN            80
#define SPO2_MAX            100

#define RATE_SIZE           8       // Rolling average window for BPM
#define MEDIAN_WINDOW       5       // Median filter window for SpO2

#define PPG_POINTS          64      // ~2.5s of live 25 Hz waveform
#define BEAT_FLASH_MS       140     // Heartbeat dot highlight duration

// ----------------------------------------------------------------------------
//  Hardware Objects
// ----------------------------------------------------------------------------
MAX30105 particleSensor;

Arduino_DataBus *gfxBus = new Arduino_ESP32SPI(
    LCD_DC_PIN, LCD_CS_PIN, LCD_SCLK_PIN, LCD_MOSI_PIN, GFX_NOT_DEFINED);
Arduino_GFX *gfx = new Arduino_ST7789(
    gfxBus, LCD_RST_PIN, 0 /*portrait*/, true /*IPS*/,
    LCD_WIDTH, LCD_HEIGHT, LCD_COL_OFFSET, LCD_ROW_OFFSET,
    LCD_COL_OFFSET, LCD_ROW_OFFSET);

// Partial LVGL render buffer (40 rows x 172 px x 2 B = 13.76 KB)
#define LVGL_BUF_ROWS       40
static uint8_t lvBuf[LCD_WIDTH * LVGL_BUF_ROWS * 2];

// ----------------------------------------------------------------------------
//  LVGL Widgets
// ----------------------------------------------------------------------------
static lv_obj_t          *lblStatus  = nullptr;
static lv_obj_t          *dotBeat    = nullptr;
static lv_obj_t          *lblBpm     = nullptr;
static lv_obj_t          *lblSpo2    = nullptr;
static lv_obj_t          *barSpo2    = nullptr;
static lv_obj_t          *chartPpg   = nullptr;
static lv_chart_series_t *seriesPpg  = nullptr;

// ----------------------------------------------------------------------------
//  Sensor & UI State
// ----------------------------------------------------------------------------
static uint32_t irBuffer[SPO2_BUF_LEN];
static uint32_t redBuffer[SPO2_BUF_LEN];
static int      spo2DecCounter = 0;
static int      spo2Index      = 0;

static byte     rates[RATE_SIZE];
static byte     rateSpot       = 0;
static int      rateFilled     = 0;
static uint32_t lastBeatMs     = 0;
static int      beatAvg        = 0;

static int32_t  spo2History[MEDIAN_WINDOW];
static int      spo2Count      = 0;

static int      g_bpm          = 0;
static int      g_spo2         = 0;
static bool     g_fingerOn     = false;

static uint32_t beatFlashUntil = 0;
static bool     beatDotLit     = false;

// Live PPG auto-scaler state (ponytail: simple EMA baseline + decaying peak
// envelope; works well for finger PPG without allocating a second ring buffer)
static float    ppgDc          = 0.0f;
static float    ppgPeak        = 150.0f;
static bool     ppgPrimed      = false;

// ----------------------------------------------------------------------------
//  LVGL Flush Callback (no byte-swap: Arduino_GFX emits big-endian RGB565)
// ----------------------------------------------------------------------------
static void lvglFlush(lv_display_t *disp, const lv_area_t *area, uint8_t *px_map)
{
  uint32_t w = area->x2 - area->x1 + 1;
  uint32_t h = area->y2 - area->y1 + 1;
  gfx->draw16bitRGBBitmap(area->x1, area->y1, (uint16_t *)px_map, w, h);
  lv_display_flush_ready(disp);
}

// ----------------------------------------------------------------------------
//  UI Helpers
// ----------------------------------------------------------------------------
static lv_obj_t *createCard(lv_obj_t *parent, int32_t h, int32_t padV, int32_t padH)
{
  lv_obj_t *card = lv_obj_create(parent);
  lv_obj_set_size(card, LV_PCT(100), h);
  lv_obj_remove_flag(card, LV_OBJ_FLAG_SCROLLABLE);
  lv_obj_set_style_bg_color(card, lv_color_hex(0x141a22), 0);
  lv_obj_set_style_bg_opa(card, LV_OPA_COVER, 0);
  lv_obj_set_style_border_color(card, lv_color_hex(0x232b36), 0);
  lv_obj_set_style_border_width(card, 1, 0);
  lv_obj_set_style_radius(card, 12, 0);
  lv_obj_set_style_pad_ver(card, padV, 0);
  lv_obj_set_style_pad_hor(card, padH, 0);
  return card;
}

static void setBeatDot(bool lit)
{
  if (beatDotLit == lit) return;
  beatDotLit = lit;
  lv_obj_set_style_bg_color(
      dotBeat, lit ? lv_color_hex(0xff5c5c) : lv_color_hex(0x2b313a), 0);
}

static void updateLed()
{
  if (!g_fingerOn)                    rgbLedWrite(RGB_LED_PIN, 0, 0, 8);    // dim blue: idle
  else if (g_bpm > 0 || g_spo2 > 0)   rgbLedWrite(RGB_LED_PIN, 0, 18, 0);   // green: live
  else                                rgbLedWrite(RGB_LED_PIN, 18, 10, 0);  // amber: settling
}

static void refreshMetricsUI()
{
  char buf[8];

  if (!g_fingerOn)
  {
    lv_label_set_text(lblStatus, "PLACE FINGER");
    lv_obj_set_style_text_color(lblStatus, lv_color_hex(0x8b949e), 0);
    lv_label_set_text(lblBpm, "--");
    lv_label_set_text(lblSpo2, "--");
    lv_bar_set_value(barSpo2, 0, LV_ANIM_OFF);
    lv_obj_set_style_bg_color(barSpo2, lv_color_hex(0x4dabf7), LV_PART_INDICATOR);
    setBeatDot(false);
    updateLed();
    return;
  }

  if (g_bpm > 0) { snprintf(buf, sizeof(buf), "%d", g_bpm); lv_label_set_text(lblBpm, buf); }
  else           { lv_label_set_text(lblBpm, "--"); }

  if (g_spo2 > 0)
  {
    snprintf(buf, sizeof(buf), "%d", g_spo2);
    lv_label_set_text(lblSpo2, buf);
    int pct = constrain((g_spo2 - SPO2_MIN) * 100 / (SPO2_MAX - SPO2_MIN), 0, 100);
    lv_obj_set_style_bg_color(barSpo2, lv_color_hex(0x4dabf7), LV_PART_INDICATOR);
    lv_bar_set_value(barSpo2, pct, LV_ANIM_OFF);
  }
  else
  {
    lv_label_set_text(lblSpo2, "--");
    int warmup = constrain(spo2Index * 100 / SPO2_BUF_LEN, 0, 100);
    lv_obj_set_style_bg_color(barSpo2, lv_color_hex(0xf0ad4e), LV_PART_INDICATOR);
    lv_bar_set_value(barSpo2, warmup, LV_ANIM_OFF);
  }

  if (g_bpm > 0 || g_spo2 > 0)
  {
    lv_label_set_text(lblStatus, "LIVE");
    lv_obj_set_style_text_color(lblStatus, lv_color_hex(0x3fb950), 0);
  }
  else
  {
    lv_label_set_text(lblStatus, "MEASURING...");
    lv_obj_set_style_text_color(lblStatus, lv_color_hex(0xf0ad4e), 0);
  }

  updateLed();
}

static void setupDisplay()
{
  pinMode(SD_CS_PIN, OUTPUT);
  digitalWrite(SD_CS_PIN, HIGH);

  if (!gfx->begin())
    Serial.println(F("WARNING: ST7789 LCD init failed."));
  gfx->fillScreen(0x0000);

  pinMode(LCD_BL_PIN, OUTPUT);
  analogWrite(LCD_BL_PIN, LCD_BL_BRIGHTNESS);

  lv_init();
  lv_tick_set_cb((lv_tick_get_cb_t)millis);

  lv_display_t *disp = lv_display_create(LCD_WIDTH, LCD_HEIGHT);
  lv_display_set_flush_cb(disp, lvglFlush);
  lv_display_set_buffers(disp, lvBuf, nullptr, sizeof(lvBuf),
                         LV_DISPLAY_RENDER_MODE_PARTIAL);

  lv_obj_t *scr = lv_screen_active();
  lv_obj_remove_flag(scr, LV_OBJ_FLAG_SCROLLABLE);
  lv_obj_set_style_bg_color(scr, lv_color_hex(0x0b0f14), 0);
  lv_obj_set_style_pad_all(scr, 8, 0);
  lv_obj_set_style_pad_row(scr, 8, 0);
  lv_obj_set_flex_flow(scr, LV_FLEX_FLOW_COLUMN);

  // --- Header row (24 px): status + live beat dot ---
  lv_obj_t *hdr = lv_obj_create(scr);
  lv_obj_set_size(hdr, LV_PCT(100), 24);
  lv_obj_remove_flag(hdr, LV_OBJ_FLAG_SCROLLABLE);
  lv_obj_set_style_bg_opa(hdr, LV_OPA_TRANSP, 0);
  lv_obj_set_style_border_width(hdr, 0, 0);
  lv_obj_set_style_pad_hor(hdr, 4, 0);
  lv_obj_set_style_pad_ver(hdr, 0, 0);
  lv_obj_set_flex_flow(hdr, LV_FLEX_FLOW_ROW);
  lv_obj_set_flex_align(hdr, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER,
                        LV_FLEX_ALIGN_CENTER);

  lblStatus = lv_label_create(hdr);
  lv_obj_set_style_text_font(lblStatus, &lv_font_montserrat_12, 0);
  lv_obj_set_style_text_color(lblStatus, lv_color_hex(0x8b949e), 0);
  lv_label_set_text(lblStatus, "STARTING...");

  dotBeat = lv_obj_create(hdr);
  lv_obj_set_size(dotBeat, 10, 10);
  lv_obj_set_style_radius(dotBeat, LV_RADIUS_CIRCLE, 0);
  lv_obj_set_style_border_width(dotBeat, 0, 0);
  lv_obj_set_style_bg_color(dotBeat, lv_color_hex(0x2b313a), 0);

  // --- Heart Rate Card (92 px) ---
  lv_obj_t *cardHr = createCard(scr, 92, 8, 12);
  lv_obj_set_flex_flow(cardHr, LV_FLEX_FLOW_COLUMN);
  lv_obj_set_flex_align(cardHr, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_START,
                        LV_FLEX_ALIGN_START);

  lv_obj_t *hrTop = lv_obj_create(cardHr);
  lv_obj_set_size(hrTop, LV_PCT(100), LV_SIZE_CONTENT);
  lv_obj_set_style_bg_opa(hrTop, LV_OPA_TRANSP, 0);
  lv_obj_set_style_border_width(hrTop, 0, 0);
  lv_obj_set_style_pad_all(hrTop, 0, 0);
  lv_obj_set_flex_flow(hrTop, LV_FLEX_FLOW_ROW);
  lv_obj_set_flex_align(hrTop, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER,
                        LV_FLEX_ALIGN_CENTER);

  lv_obj_t *capHr = lv_label_create(hrTop);
  lv_obj_set_style_text_font(capHr, &lv_font_montserrat_12, 0);
  lv_obj_set_style_text_color(capHr, lv_color_hex(0x8b949e), 0);
  lv_label_set_text(capHr, "HEART RATE");

  lv_obj_t *unitHr = lv_label_create(hrTop);
  lv_obj_set_style_text_font(unitHr, &lv_font_montserrat_12, 0);
  lv_obj_set_style_text_color(unitHr, lv_color_hex(0xff6b6b), 0);
  lv_label_set_text(unitHr, "BPM");

  lblBpm = lv_label_create(cardHr);
  lv_obj_set_style_text_font(lblBpm, &lv_font_montserrat_48, 0);
  lv_obj_set_style_text_color(lblBpm, lv_color_hex(0xff6b6b), 0);
  lv_label_set_text(lblBpm, "--");

  // --- SpO2 Card (100 px) ---
  lv_obj_t *cardO2 = createCard(scr, 100, 8, 12);
  lv_obj_set_flex_flow(cardO2, LV_FLEX_FLOW_COLUMN);
  lv_obj_set_flex_align(cardO2, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_START,
                        LV_FLEX_ALIGN_START);

  lv_obj_t *o2Top = lv_obj_create(cardO2);
  lv_obj_set_size(o2Top, LV_PCT(100), LV_SIZE_CONTENT);
  lv_obj_set_style_bg_opa(o2Top, LV_OPA_TRANSP, 0);
  lv_obj_set_style_border_width(o2Top, 0, 0);
  lv_obj_set_style_pad_all(o2Top, 0, 0);
  lv_obj_set_flex_flow(o2Top, LV_FLEX_FLOW_ROW);
  lv_obj_set_flex_align(o2Top, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER,
                        LV_FLEX_ALIGN_CENTER);

  lv_obj_t *capO2 = lv_label_create(o2Top);
  lv_obj_set_style_text_font(capO2, &lv_font_montserrat_12, 0);
  lv_obj_set_style_text_color(capO2, lv_color_hex(0x8b949e), 0);
  lv_label_set_text(capO2, "SpO2");

  lv_obj_t *unitO2 = lv_label_create(o2Top);
  lv_obj_set_style_text_font(unitO2, &lv_font_montserrat_12, 0);
  lv_obj_set_style_text_color(unitO2, lv_color_hex(0x4dabf7), 0);
  lv_label_set_text(unitO2, "%");

  lblSpo2 = lv_label_create(cardO2);
  lv_obj_set_style_text_font(lblSpo2, &lv_font_montserrat_48, 0);
  lv_obj_set_style_text_color(lblSpo2, lv_color_hex(0x4dabf7), 0);
  lv_label_set_text(lblSpo2, "--");

  barSpo2 = lv_bar_create(cardO2);
  lv_obj_set_size(barSpo2, LV_PCT(100), 5);
  lv_bar_set_range(barSpo2, 0, 100);
  lv_bar_set_value(barSpo2, 0, LV_ANIM_OFF);
  lv_obj_set_style_bg_color(barSpo2, lv_color_hex(0x232b36), LV_PART_MAIN);
  lv_obj_set_style_bg_color(barSpo2, lv_color_hex(0x4dabf7), LV_PART_INDICATOR);
  lv_obj_set_style_radius(barSpo2, 3, LV_PART_MAIN);
  lv_obj_set_style_radius(barSpo2, 3, LV_PART_INDICATOR);

  // --- Live PPG Waveform Card (64 px) ---
  lv_obj_t *cardPpg = createCard(scr, 64, 4, 4);
  chartPpg = lv_chart_create(cardPpg);
  lv_obj_set_size(chartPpg, LV_PCT(100), LV_PCT(100));
  lv_chart_set_type(chartPpg, LV_CHART_TYPE_LINE);
  lv_chart_set_point_count(chartPpg, PPG_POINTS);
  lv_chart_set_update_mode(chartPpg, LV_CHART_UPDATE_MODE_SHIFT);
  lv_chart_set_range(chartPpg, LV_CHART_AXIS_PRIMARY_Y, -100, 100);
  lv_chart_set_div_line_count(chartPpg, 3, 0);
  lv_obj_set_style_bg_opa(chartPpg, LV_OPA_TRANSP, 0);
  lv_obj_set_style_border_width(chartPpg, 0, 0);
  lv_obj_set_style_pad_all(chartPpg, 0, 0);
  lv_obj_set_style_line_color(chartPpg, lv_color_hex(0x1e2631), LV_PART_MAIN);
  lv_obj_set_style_line_width(chartPpg, 2, LV_PART_ITEMS);
  lv_obj_set_style_size(chartPpg, 0, 0, LV_PART_INDICATOR);

  seriesPpg = lv_chart_add_series(chartPpg, lv_color_hex(0xff6b6b),
                                  LV_CHART_AXIS_PRIMARY_Y);
  lv_chart_set_all_value(chartPpg, seriesPpg, 0);

  lv_timer_handler();
}

// ----------------------------------------------------------------------------
//  Sensor & Signal Processing
// ----------------------------------------------------------------------------
static void pollOne(uint32_t *red, uint32_t *ir)
{
  while (!particleSensor.available())
    particleSensor.check();

  *red = particleSensor.getRed();
  *ir  = particleSensor.getIR();
  particleSensor.nextSample();
}

static void resetMeasurementState()
{
  rateSpot       = 0;
  rateFilled     = 0;
  beatAvg        = 0;
  lastBeatMs     = 0;
  spo2Count      = 0;
  spo2Index      = 0;
  spo2DecCounter = 0;
  g_bpm          = 0;
  g_spo2         = 0;
  ppgPrimed      = false;
  ppgPeak        = 150.0f;
  lv_chart_set_all_value(chartPpg, seriesPpg, 0);
}

static void pushReading(int32_t value, int32_t *history, int *count)
{
  for (int i = 1; i < MEDIAN_WINDOW; i++)
    history[i - 1] = history[i];
  history[MEDIAN_WINDOW - 1] = value;
  if (*count < MEDIAN_WINDOW) (*count)++;
}

static int32_t medianOf(const int32_t *history, int count)
{
  int32_t tmp[MEDIAN_WINDOW];
  int start = MEDIAN_WINDOW - count;
  for (int i = 0; i < count; i++)
    tmp[i] = history[start + i];

  for (int i = 1; i < count; i++)
  {
    int32_t key = tmp[i];
    int j = i - 1;
    while (j >= 0 && tmp[j] > key) { tmp[j + 1] = tmp[j]; j--; }
    tmp[j + 1] = key;
  }
  return tmp[count / 2];
}

static void registerBeat(uint32_t ir)
{
  if (!checkForBeat(ir)) return;

  uint32_t now = millis();
  setBeatDot(true);
  beatFlashUntil = now + BEAT_FLASH_MS;

  if (lastBeatMs != 0)
  {
    uint32_t delta = now - lastBeatMs;
    if (delta > 0)
    {
      float bpm = 60000.0f / (float)delta;
      if (bpm >= HR_MIN && bpm <= HR_MAX)
      {
        rates[rateSpot++] = (byte)bpm;
        rateSpot %= RATE_SIZE;
        if (rateFilled < RATE_SIZE) rateFilled++;

        long sum = 0;
        for (int i = 0; i < rateFilled; i++) sum += rates[i];
        beatAvg = sum / rateFilled;
        g_bpm   = beatAvg;
        refreshMetricsUI();
      }
    }
  }
  lastBeatMs = now;
}

static void pushPpgSample(uint32_t ir)
{
  if (!ppgPrimed)
  {
    ppgDc     = (float)ir;
    ppgPeak   = 150.0f;
    ppgPrimed = true;
  }

  ppgDc += ((float)ir - ppgDc) * 0.08f;
  // Invert AC so systolic blood-volume peaks point upward
  float ac = -(float)((float)ir - ppgDc);
  float mag = fabsf(ac);
  ppgPeak = (mag > ppgPeak) ? mag : max(80.0f, ppgPeak * 0.985f);

  int32_t scaled = (int32_t)constrain((ac / ppgPeak) * 85.0f, -100.0f, 100.0f);
  lv_chart_set_next_value(chartPpg, seriesPpg, scaled);
}

// ----------------------------------------------------------------------------
//  setup()
// ----------------------------------------------------------------------------
void setup()
{
  Serial.begin(SERIAL_BAUD);
  // Time-box USB-CDC wait so the device boots on wall power with no host open.
  const uint32_t serialStart = millis();
  while (!Serial && (millis() - serialStart) < 2000) { delay(10); }
  delay(100);
  Serial.println(F("\nESP32-C6-LCD-1.47 + MAX30102 O2/HR Monitor starting..."));

  setupDisplay();

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(400000);

  if (!particleSensor.begin(Wire, I2C_SPEED_FAST))
  {
    Serial.println(F("ERROR: MAX30102 not found. Check wiring/power (3.3V)."));
    lv_label_set_text(lblStatus, "NO SENSOR");
    lv_obj_set_style_text_color(lblStatus, lv_color_hex(0xff5c5c), 0);
    rgbLedWrite(RGB_LED_PIN, 40, 0, 0);
    while (true) { lv_timer_handler(); delay(100); }
  }

  // Exact sensor setup tuned for pulse oximetry (100 Hz FIFO, 18-bit ADC)
  particleSensor.setup(
      60    /*ledBrightness ~11 mA*/,
      4     /*sampleAverage*/,
      2     /*ledMode: Red + IR*/,
      400   /*sampleRate -> 100 Hz FIFO*/,
      411   /*pulseWidth -> 18-bit*/,
      4096  /*adcRange*/);

  // Keep both LEDs at full 0x3C (never drop to 0x0A — too dim for finger detection)
  particleSensor.setPulseAmplitudeRed(0x3C);
  particleSensor.setPulseAmplitudeIR(0x3C);

  refreshMetricsUI();
  Serial.println(F("Ready. Place finger on sensor."));
}

// ----------------------------------------------------------------------------
//  loop()
// ----------------------------------------------------------------------------
void loop()
{
  lv_timer_handler();

  if (beatDotLit && (int32_t)(millis() - beatFlashUntil) >= 0)
    setBeatDot(false);

  uint32_t red, ir;
  pollOne(&red, &ir);

  // Immediate finger-presence handling
  if (ir < FINGER_IR_THRESHOLD)
  {
    if (g_fingerOn)
    {
      g_fingerOn = false;
      resetMeasurementState();
      refreshMetricsUI();
      Serial.print(F("No finger (IR="));
      Serial.print(ir);
      Serial.println(F(")"));
    }
    return;
  }

  if (!g_fingerOn)
  {
    g_fingerOn = true;
    resetMeasurementState();
    refreshMetricsUI();
  }

  // Heart rate at full 100 Hz
  registerBeat(ir);

  // 4:1 decimation -> 25 Hz for PPG waveform + Maxim SpO2 window
  if (++spo2DecCounter >= SPO2_DECIMATION)
  {
    spo2DecCounter = 0;
    pushPpgSample(ir);

    redBuffer[spo2Index] = red;
    irBuffer[spo2Index]  = ir;
    spo2Index++;

    // Update warmup bar smoothly during initial 4-second SpO2 fill
    if (g_spo2 == 0 && (spo2Index % 5 == 0))
      refreshMetricsUI();

    if (spo2Index >= SPO2_BUF_LEN)
    {
      int32_t spo2Raw = 0, maximHrIgnored = 0;
      int8_t  validSpo2 = 0, validHrIgnored = 0;

      maxim_heart_rate_and_oxygen_saturation(
          irBuffer, SPO2_BUF_LEN, redBuffer,
          &spo2Raw, &validSpo2, &maximHrIgnored, &validHrIgnored);

      if (validSpo2 && spo2Raw >= SPO2_MIN && spo2Raw <= SPO2_MAX)
        pushReading(spo2Raw, spo2History, &spo2Count);

      g_spo2 = (spo2Count > 0) ? medianOf(spo2History, spo2Count) : 0;
      refreshMetricsUI();

      Serial.print(F("HR: "));
      if (g_bpm > 0) Serial.print(g_bpm); else Serial.print(F("--"));
      Serial.print(F(" BPM  |  SpO2: "));
      if (g_spo2 > 0) Serial.print(g_spo2); else Serial.print(F("--"));
      Serial.println(F(" %"));

      // Slide window by 25 samples (+1 second)
      for (int32_t i = SPO2_SLIDE_STEP; i < SPO2_BUF_LEN; i++)
      {
        redBuffer[i - SPO2_SLIDE_STEP] = redBuffer[i];
        irBuffer[i - SPO2_SLIDE_STEP]  = irBuffer[i];
      }
      spo2Index = SPO2_BUF_LEN - SPO2_SLIDE_STEP;
    }
  }
}
