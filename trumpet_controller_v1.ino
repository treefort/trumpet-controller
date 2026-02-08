// Trumpet Controller v1 — Optimized for low latency
// ESP32 + 3x closed-loop stepper drivers + 3x analog valve inputs
// Hardware timer ISR for deterministic step pulse generation
#include <soc/gpio_struct.h>

// === Pin Definitions ===
const uint8_t PUL_PIN_v1 = 25, DIR_PIN_v1 = 26, ENA_PIN_v1 = 27, ALM_PIN_v1 = 33;
const uint8_t PUL_PIN_v2 = 23, DIR_PIN_v2 = 22, ENA_PIN_v2 = 31, ALM_PIN_v2 = 30;
const uint8_t PUL_PIN_v3 = 17, DIR_PIN_v3 = 16, ENA_PIN_v3 = 15, ALM_PIN_v3 = 8;

const uint8_t VALVE_PIN_1 = 36;
const uint8_t VALVE_PIN_2 = 39;
const uint8_t VALVE_PIN_3 = 34;

// === ADC Calibration (raw 12-bit counts, adjust per unit) ===
const float VALVE1_ADC_MIN = 1580.0f;
const float VALVE2_ADC_MIN = 1650.0f;
const float VALVE3_ADC_MIN = 1650.0f;
const float VALVE_ADC_MAX  = 2500.0f;

// === Motor Configuration ===
const uint16_t STEPS_PER_REV   = 400;
const uint16_t HALF_TURN_STEPS = STEPS_PER_REV / 2;

// === Step Timing (in timer ticks, each tick = TICK_US microseconds) ===
const uint16_t TICK_US          = 50;   // Timer ISR period (50µs = 20kHz)
const uint16_t PULSE_HIGH_TICKS = 2;    // 100µs pulse high
const uint16_t PULSE_LOW_MIN    = 2;    // 100µs min low → 5000 steps/sec max
const uint16_t PULSE_LOW_START  = 6;    // 300µs starting low → 2500 steps/sec initial
const uint16_t ACCEL_PER_STEP   = 1;    // Ticks to shave off low phase per step (~1.5ms ramp)

// === Input Filtering ===
const float    EMA_ALPHA          = 0.7f;  // Higher = faster response, less smoothing
const uint32_t ANALOG_INTERVAL_MS = 5;     // 200Hz sampling rate (was 40ms / 25Hz)

// === Stepper State (shared with ISR) ===
struct StepperState {
    uint8_t pulPin;
    uint8_t dirPin;
    volatile int currentStep;
    volatile int targetStep;
    bool pulsePhase;    // true = pulse HIGH, false = LOW/idle
    bool currentDir;    // last direction set (true = positive)
    uint16_t tickCount;
    uint16_t lowTicks;  // current LOW-phase duration (acceleration state)
};

static StepperState steppers[3];
static hw_timer_t *stepTimer = NULL;

// --- Fast GPIO for ISR (all step/dir pins are < 32) ---
static inline void IRAM_ATTR gpioSet(uint8_t pin) {
    GPIO.out_w1ts = (1UL << pin);
}
static inline void IRAM_ATTR gpioClear(uint8_t pin) {
    GPIO.out_w1tc = (1UL << pin);
}

// --- Timer ISR: deterministic step pulse generation for all three motors ---
void IRAM_ATTR onStepTimer() {
    for (int i = 0; i < 3; i++) {
        StepperState &s = steppers[i];

        if (s.pulsePhase) {
            // HIGH phase: hold pulse, then end it and count the step
            if (++s.tickCount >= PULSE_HIGH_TICKS) {
                gpioClear(s.pulPin);
                s.pulsePhase = false;
                s.tickCount = 0;
                s.currentStep += s.currentDir ? 1 : -1;
                // Accelerate: shorten low phase toward max speed
                if (s.lowTicks > PULSE_LOW_MIN) {
                    s.lowTicks -= ACCEL_PER_STEP;
                    if (s.lowTicks < PULSE_LOW_MIN) s.lowTicks = PULSE_LOW_MIN;
                }
            }
        } else {
            // LOW/idle phase
            int delta = s.targetStep - s.currentStep;
            if (delta == 0) {
                s.tickCount = 0;
                s.lowTicks = PULSE_LOW_START;  // Reset acceleration for next move
                continue;
            }

            if (++s.tickCount >= s.lowTicks) {
                bool dir = (delta > 0);
                if (dir != s.currentDir) {
                    // Direction changed: update pin, reset acceleration,
                    // skip this tick to guarantee direction setup time (>=50µs)
                    s.currentDir = dir;
                    s.lowTicks = PULSE_LOW_START;
                    if (dir) gpioClear(s.dirPin);  // positive → DIR LOW (matches original)
                    else     gpioSet(s.dirPin);     // negative → DIR HIGH
                    s.tickCount = 0;
                } else {
                    // Start pulse
                    gpioSet(s.pulPin);
                    s.pulsePhase = true;
                    s.tickCount = 0;
                }
            }
        }
    }
}

// --- Input Processing ---
static float filtered[3] = {0, 0, 0};
static bool filterInit = false;

static float fmap_clamped(float x, float in_min, float in_max, float out_min, float out_max) {
    float t = (x - in_min) / (in_max - in_min);
    if (t < 0.0f) t = 0.0f;
    if (t > 1.0f) t = 1.0f;
    return out_min + t * (out_max - out_min);
}

static float invCirc(float pos) {
    return sqrtf(1.0f - (1.0f - pos) * (1.0f - pos));
}

void setup() {
    // Stepper pins
    pinMode(PUL_PIN_v1, OUTPUT); pinMode(DIR_PIN_v1, OUTPUT);
    pinMode(ENA_PIN_v1, OUTPUT); pinMode(ALM_PIN_v1, INPUT);
    pinMode(PUL_PIN_v2, OUTPUT); pinMode(DIR_PIN_v2, OUTPUT);
    pinMode(ENA_PIN_v2, OUTPUT); pinMode(ALM_PIN_v2, INPUT);
    pinMode(PUL_PIN_v3, OUTPUT); pinMode(DIR_PIN_v3, OUTPUT);
    pinMode(ENA_PIN_v3, OUTPUT);
    delay(50);

    // Enable drivers
    digitalWrite(ENA_PIN_v1, LOW);
    digitalWrite(ENA_PIN_v2, LOW);
    digitalWrite(ENA_PIN_v3, LOW);

    // Set initial direction pins to match currentDir=false (DIR HIGH)
    digitalWrite(DIR_PIN_v1, HIGH);
    digitalWrite(DIR_PIN_v2, HIGH);
    digitalWrite(DIR_PIN_v3, HIGH);
    delay(50);

    // Initialize stepper states
    steppers[0] = {PUL_PIN_v1, DIR_PIN_v1, 0, 0, false, false, 0, PULSE_LOW_START};
    steppers[1] = {PUL_PIN_v2, DIR_PIN_v2, 0, 0, false, false, 0, PULSE_LOW_START};
    steppers[2] = {PUL_PIN_v3, DIR_PIN_v3, 0, 0, false, false, 0, PULSE_LOW_START};

    // Hardware timer: 1MHz base clock, ISR fires every TICK_US microseconds
    stepTimer = timerBegin(1000000);
    timerAttachInterrupt(stepTimer, &onStepTimer);
    timerAlarm(stepTimer, TICK_US, true, 0);
}

void loop() {
    static uint32_t lastAnalog = 0;
    uint32_t now = millis();

    if (now - lastAnalog >= ANALOG_INTERVAL_MS) {
        lastAnalog = now;

        float raw[3] = {
            (float)analogRead(VALVE_PIN_1),
            (float)analogRead(VALVE_PIN_2),
            (float)analogRead(VALVE_PIN_3)
        };

        // EMA filter: removes ADC jitter without adding significant lag
        if (!filterInit) {
            filtered[0] = raw[0];
            filtered[1] = raw[1];
            filtered[2] = raw[2];
            filterInit = true;
        } else {
            for (int i = 0; i < 3; i++)
                filtered[i] += EMA_ALPHA * (raw[i] - filtered[i]);
        }

        // Map filtered ADC → normalized position → eased position → target steps
        float pos[3] = {
            invCirc(fmap_clamped(filtered[0], VALVE1_ADC_MIN, VALVE_ADC_MAX, 1.0f, 0.0f)),
            invCirc(fmap_clamped(filtered[1], VALVE2_ADC_MIN, VALVE_ADC_MAX, 1.0f, 0.0f)),
            invCirc(fmap_clamped(filtered[2], VALVE3_ADC_MIN, VALVE_ADC_MAX, 1.0f, 0.0f))
        };

        for (int i = 0; i < 3; i++)
            steppers[i].targetStep = (int)roundf(pos[i] * HALF_TURN_STEPS);
    }
}
