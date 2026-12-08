// ============================================================
//  Music Visualiser — ESP32 + INMP441 + 32x8 WS2812B Matrix
//
//  Libraries needed (Tools -> Manage Libraries):
//    - FastLED    by Daniel Garcia
//    - arduinoFFT by Enrique Condes (v2)
//
//  INMP441: VDD=3.3V  GND=GND  SD=GPIO22  SCK=GPIO14  WS=GPIO15  L/R=GND
//  LEDs:    5V supply, GND shared with ESP32, DIN=GPIO5 via 330ohm resistor
// ============================================================

#include <FastLED.h>
#include <I2S.h>
#include <arduinoFFT.h>

// ── Pins ─────────────────────────────────────────────────────
#define LED_PIN      5
#define I2S_SCK_PIN  14
#define I2S_WS_PIN   15
#define I2S_SD_PIN   22

// ── Matrix ───────────────────────────────────────────────────
#define MATRIX_W     32
#define MATRIX_H     8
#define NUM_LEDS     (MATRIX_W * MATRIX_H)
#define SPEC_COLS    30
#define SPEC_OFFSET  5               // skip first 5 bands (hardware noise floor)
#define SPEC_USABLE  (SPEC_COLS - SPEC_OFFSET)  // 25 displayable bands

// ── FFT ──────────────────────────────────────────────────────
#define SAMPLES      256
#define SAMPLE_RATE  16000

// ── Tuning ───────────────────────────────────────────────────
#define SENSITIVITY       2.0f
#define DECAY_RATE        1
#define PEAK_HOLD_MS      600
#define BEAT_HOLD_MS      100
#define DC_ALPHA          0.999f
#define LOG_STRENGTH      1.5f

// ── Beat detection tuning ────────────────────────────────────
#define FLUX_HIST         43
#define FLUX_THRESH       1.8f
#define FLUX_MIN          200.0f
#define BEAT_COOLDOWN_MS  250

// ── Colours ──────────────────────────────────────────────────
const CRGB BAR_COLORS[MATRIX_H] = {
    CRGB(  0, 255,   0),
    CRGB( 80, 255,   0),
    CRGB(160, 255,   0),
    CRGB(255, 200,   0),
    CRGB(255, 140,   0),
    CRGB(255,  60,   0),
    CRGB(255,  20,   0),
    CRGB(255,   0,   0),
};
const CRGB PEAK_COLOR = CRGB(255, 255, 255);
const CRGB BEAT_COLOR = CRGB(  0, 140, 255);

// ── Globals ──────────────────────────────────────────────────
CRGB leds[NUM_LEDS];

double vReal[SAMPLES];
double vImag[SAMPLES];
ArduinoFFT<double> afft(vReal, vImag, SAMPLES, SAMPLE_RATE);

int           barHeight [SPEC_USABLE];
int           peakRow   [SPEC_USABLE];
unsigned long peakTimer [SPEC_USABLE];
float         bandAmp   [SPEC_COLS];
float         prevAmp   [SPEC_COLS];

double bandNoise[SPEC_COLS] = {
    65099415552.0, 65099415552.0, 65099415552.0, 65099415552.0, 65099415552.0,
    2073768704.0,  2073768704.0,  961809984.0,   961809984.0,   746029632.0,
    680028288.0,   680028288.0,   635830976.0,   583957760.0,   534450816.0,
    420523936.0,   375536928.0,   335137152.0,   249423952.0,   243065376.0,
    210958544.0,   166323424.0,   158840032.0,   135412896.0,   132915288.0,
    125685848.0,   132855848.0,   147325968.0,   242621136.0,   802714624.0
};

unsigned long beatExpiry   = 0;
unsigned long lastBeatTime = 0;

float fluxBuf[FLUX_HIST];
int   fluxIdx  = 0;
bool  fluxFull = false;

float dc_offset = 0.0f;

// ── XY mapping ───────────────────────────────────────────────
inline int xy(int col, int row) {
    if (col < 0 || col >= MATRIX_W || row < 0 || row >= MATRIX_H) return 0;
    return (col % 2 == 0)
        ? col * MATRIX_H + row
        : col * MATRIX_H + (MATRIX_H - 1 - row);
}

// ── Audio ─────────────────────────────────────────────────────
void read_audio() {
    for (int i = 0; i < SAMPLES; i++) {
        while (!I2S.available());
        int32_t raw = I2S.read();
        dc_offset = DC_ALPHA * dc_offset + (1.0f - DC_ALPHA) * (float)raw;
        vReal[i]  = (double)(raw - (int32_t)dc_offset);
        vImag[i]  = 0.0;
    }
}

// ── FFT ──────────────────────────────────────────────────────
void run_fft() {
    afft.windowing(FFTWindow::Hann, FFTDirection::Forward);
    afft.compute(FFTDirection::Forward);
    afft.complexToMagnitude();
}

// ── Band mapping ─────────────────────────────────────────────
void compute_bands() {
    float hzPerBin = (float)SAMPLE_RATE / SAMPLES;
    int   binLow   = max(1,             (int)( 40.0f / hzPerBin));
    int   binHigh  = min(SAMPLES/2 - 1, (int)(8000.0f / hzPerBin));
    float logLow   = log10f((float)binLow);
    float logHigh  = log10f((float)binHigh);
    float logStep  = (logHigh - logLow) / SPEC_COLS;

    for (int b = 0; b < SPEC_COLS; b++) {
        int s = (int)powf(10.0f, logLow +  b      * logStep);
        int e = (int)powf(10.0f, logLow + (b + 1) * logStep);
        if (e <= s) e = s + 1;
        e = min(e, SAMPLES / 2 - 1);
        double peak = 0;
        for (int k = s; k <= e; k++) {
            if (vReal[k] > peak) peak = vReal[k];
        }
        double gate = bandNoise[b] * 2.0;
        bandAmp[b] = (float)((peak > gate) ? (peak - gate) : 0.0);
    }
}

// ── Beat detection ───────────────────────────────────────────
bool detect_beat() {
    float flux = 0.0f;
    for (int b = SPEC_OFFSET; b < SPEC_COLS; b++) {
        float delta = bandAmp[b] - prevAmp[b];
        if (delta > 0) flux += delta;
        prevAmp[b] = bandAmp[b];
    }

    fluxBuf[fluxIdx % FLUX_HIST] = flux;
    fluxIdx++;
    if (fluxIdx >= FLUX_HIST) fluxFull = true;
    if (!fluxFull) return false;

    float avg = 0.0f;
    for (int i = 0; i < FLUX_HIST; i++) avg += fluxBuf[i];
    avg /= FLUX_HIST;

    unsigned long now = millis();
    bool triggered = (avg > FLUX_MIN)
                  && (flux > avg * FLUX_THRESH)
                  && (now - lastBeatTime > BEAT_COOLDOWN_MS);

    if (triggered) lastBeatTime = now;
    return triggered;
}

// ── Draw ─────────────────────────────────────────────────────
void draw_frame(bool beat) {
    FastLED.clear();
    unsigned long now = millis();
    if (beat) beatExpiry = now + BEAT_HOLD_MS;

    float maxAmp = 1.0f;
    for (int b = SPEC_OFFSET; b < SPEC_COLS; b++) {
        if (bandAmp[b] > maxAmp) maxAmp = bandAmp[b];
    }

    for (int col = 0; col < SPEC_USABLE; col++) {
        float norm = (bandAmp[col + SPEC_OFFSET] / maxAmp) * SENSITIVITY;
        norm = constrain(norm, 0.0f, 1.0f);
        int target = (int)(log10f(1.0f + norm * (powf(10.0f, LOG_STRENGTH) - 1.0f)) / LOG_STRENGTH * MATRIX_H);
        target = constrain(target, 0, MATRIX_H);

        if (target >= barHeight[col]) {
            barHeight[col] = target;
        } else {
            barHeight[col] = max(0, barHeight[col] - DECAY_RATE);
        }

        if (barHeight[col] >= peakRow[col]) {
            peakRow[col]   = barHeight[col];
            peakTimer[col] = now;
        } else if (now - peakTimer[col] > PEAK_HOLD_MS) {
            if (peakRow[col] > 0) peakRow[col]--;
            peakTimer[col] = now;
        }

        for (int row = 0; row < barHeight[col]; row++) {
            leds[xy(col, MATRIX_H - 1 - row)] = BAR_COLORS[row];
        }

        if (peakRow[col] > 0) {
            int pr = MATRIX_H - peakRow[col];
            if (pr >= 0 && pr < MATRIX_H)
                leds[xy(col, pr)] = PEAK_COLOR;
        }
    }

    if (now < beatExpiry) {
        for (int col = SPEC_USABLE; col < MATRIX_W; col++)
            for (int row = 0; row < MATRIX_H; row++)
                leds[xy(col, row)] = BEAT_COLOR;
    }

    FastLED.show();
}

// ── Startup tests ────────────────────────────────────────────
void led_test() {
    Serial.println("[TEST] LED flash + column sweep");
    fill_solid(leds, NUM_LEDS, CRGB(30, 30, 30));
    FastLED.show();
    delay(1000);
    FastLED.clear(); FastLED.show(); delay(200);
    for (int col = 0; col < MATRIX_W; col++) {
        FastLED.clear();
        for (int row = 0; row < MATRIX_H; row++)
            leds[xy(col, row)] = CRGB(0, 80, 200);
        FastLED.show();
        delay(40);
    }
    FastLED.clear(); FastLED.show();
    Serial.println("[TEST] LED done\n");
}

void mic_test() {
    Serial.println("[TEST] Mic — clap or speak for 3 seconds:");
    unsigned long end = millis() + 3000;
    while (millis() < end) {
        if (!I2S.available()) continue;
        int32_t raw = I2S.read();
        dc_offset = DC_ALPHA * dc_offset + (1.0f - DC_ALPHA) * (float)raw;
        int32_t s = abs(raw - (int32_t)dc_offset);
        int bl = constrain((int)(s / 50000), 0, 40);
        char bar[41];
        for (int i = 0; i < 40; i++) bar[i] = (i < bl) ? '#' : '-';
        bar[40] = '\0';
        Serial.printf("  peak: %8d  [%s]\n", s, bar);
        delay(100);
    }
    Serial.println("[TEST] Mic done\n");
}

// ── Setup & loop ─────────────────────────────────────────────
void setup() {
    Serial.begin(115200);
    delay(500);
    Serial.println("\n=== Music Visualiser ===\n");

    FastLED.addLeds<WS2812B, LED_PIN, GRB>(leds, NUM_LEDS);
    FastLED.setBrightness(80);
    FastLED.clear(); FastLED.show();

    led_test();

    I2S.setSckPin(I2S_SCK_PIN);
    I2S.setFsPin(I2S_WS_PIN);
    I2S.setDataPin(I2S_SD_PIN);
    if (!I2S.begin(I2S_PHILIPS_MODE, SAMPLE_RATE, 32)) {
        Serial.println("[ERROR] I2S failed!");
        while (true);
    }
    Serial.println("[OK] I2S started\n");

    mic_test();

    memset(barHeight, 0, sizeof(barHeight));
    memset(peakRow,   0, sizeof(peakRow));
    memset(peakTimer, 0, sizeof(peakTimer));
    memset(fluxBuf,   0, sizeof(fluxBuf));
    memset(prevAmp,   0, sizeof(prevAmp));

    Serial.println("Running!");
}

unsigned long lastDebug = 0;

void loop() {
    read_audio();
    run_fft();
    compute_bands();

    bool beat = detect_beat();
    draw_frame(beat);

    if (millis() - lastDebug > 500) {
        lastDebug = millis();
        float maxAmp = 0; int maxBand = 0;
        for (int b = SPEC_OFFSET; b < SPEC_COLS; b++) {
            if (bandAmp[b] > maxAmp) { maxAmp = bandAmp[b]; maxBand = b; }
        }
        Serial.printf("  loudest band: %2d  amp: %.0f  beat: %s\n",
                      maxBand, maxAmp, beat ? "BEAT" : "----");
    }
}