#include <I2S.h>
#include <math.h>

#define TABLE_SIZE 256
#define NUM_HARMONICS 64

const int sampleRate = 8000;
const int baseFrequency = 1;

int16_t sineTable[TABLE_SIZE];

uint16_t basePhase = 0;
uint16_t basePhaseIncrement;

uint8_t amplitude[NUM_HARMONICS];

// ---------------- SENSOR STATE ----------------
int sensorValues[64];
int currentMuxAddress = 0;
int muxInputPins[4] = {A0, A1, A2, A3};
int addressPins[4] = {10, 11, 12, 13};

// ---------------- SETUP ----------------
void setup() {
  Serial.begin(9600);

  for (int i = 0; i < TABLE_SIZE; i++) {
    float a = (2.0 * PI * i) / TABLE_SIZE;
    sineTable[i] = (int16_t)(sin(a) * 32767);
  }

  if (!I2S.begin(I2S_PHILIPS_MODE, sampleRate, 16)) {
    while (1);
  }

  basePhaseIncrement = (uint32_t)baseFrequency * 65536UL / sampleRate;

  for (int i = 0; i < 4; i++) {
    pinMode(addressPins[i], OUTPUT);
  } 
  setMuxAddress(0);
  computeHarmonicMultipliers();
  initPhaseOffsets();
}



// ---------------- AUDIO ----------------
uint16_t harmonicMultipliers[64];

void computeHarmonicMultipliers() {
    // A1 = 55Hz as lowest note, giving range 55Hz–1976Hz (A1 to B6)
    float lowestFreq = 55.0;
    
    for (int i = 0; i < 64; i++) {
        float freq = lowestFreq * pow(2.0, i / 12.0);
        harmonicMultipliers[i] = (uint16_t)(freq + 0.5); // round to nearest Hz
    }
}

uint16_t phaseOffsets[NUM_HARMONICS];

void initPhaseOffsets() {
    randomSeed(analogRead(A5)); // floating pin for entropy
    for (int i = 0; i < NUM_HARMONICS; i++) {
        phaseOffsets[i] = random(65536);
    }
}

inline int16_t generateSample() {
  int32_t mix = 0;
  uint16_t p = basePhase;

  for (int i = 0; i < NUM_HARMONICS; i++) {
    uint8_t amp = amplitude[i];
    if (!amp) continue;

    uint16_t hp = (p + phaseOffsets[i]) * harmonicMultipliers[i];
    int16_t s = sineTable[hp >> 8];

    mix += (s * amp) >> 8;
  }

  basePhase += basePhaseIncrement;

  return (int16_t)(mix >> 3);
}

// ---------------- AMPLITUDE UPDATE ----------------
// Maps a single sensor reading to amplitude and applies IIR smoothing.
// Sensor range 300–1023 maps to amplitude 0–255.
// Values below 300 clamp to 0.
// Smoothing: amplitude = (amplitude * 7 + newTarget) >> 3
// This weights 7/8 toward the old value (fast decay, slow attack).
// Swap the weight to (amplitude + newTarget * 7) >> 3 for slow decay instead.


void updateAmplitude(int index, int sensorValue) {
  uint8_t target;

  if (sensorValue <= 300) {
    target = 0;
  } else {
    // Map 300–1023 → 0–255
    // Range is 723 counts. Multiply by 255 then divide by 723.
    // Use 32-bit intermediary to avoid overflow (723 * 255 = 184365, fits in int32_t).
    int32_t scaled = ((int32_t)(sensorValue - 300) * 255) / 723;
    target = (uint8_t)(scaled > 255 ? 255 : scaled);
  }

  // IIR low-pass smoothing — all integer, no floats
  // Weight: 7/8 old + 1/8 new (shift by 3)
  amplitude[index] = (uint8_t)(((uint16_t)amplitude[index] * 3 + target) >> 2);
}



// ---------------- SENSOR STEP ----------------


void updateSensorsStep() {
  // Read all 4 mux channels at the current address 
  for (int pin = 0; pin < 4; pin++) {
    int value = analogRead(muxInputPins[pin]);
    int index = currentMuxAddress + pin * 16;
    sensorValues[index] = value;
    updateAmplitude(index, value);
  }
  // Advance address and set it NOW so the mux settles
  // during all the audio/other work before the next call
  currentMuxAddress++;
  if (currentMuxAddress >= 16) currentMuxAddress = 0;
  setMuxAddress(currentMuxAddress);
}

void setMuxAddress(int address) {
  for (int i = 0; i < 4; i++) {
    digitalWrite(addressPins[i], (address >> i) & 0x01);
  }
}

// ---------------- LOOP ----------------

// Buffer holds interleaved stereo frames (L + R per frame).
// Tune AUDIO_BUF_FRAMES to balance latency vs. how often sensor reads run:
//   smaller = more sensor updates per second, higher glitch risk
//   larger  = fewer sensor updates, more audio headroom
#define AUDIO_BUF_FRAMES 128
int16_t audioBuf[AUDIO_BUF_FRAMES * 2]; // interleaved: L0,R0, L1,R1, ...

void loop() {

  // 1. CHECK HOW MUCH SPACE IS AVAILABLE IN THE I2S FIFO
  int writable = I2S.availableForWrite(); // unit: int16_t samples
  int frames   = writable / 2;           // each stereo frame = 2 samples
  if (frames > AUDIO_BUF_FRAMES) frames = AUDIO_BUF_FRAMES;

  // 2. FILL LOCAL BUFFER AND WRITE IN ONE NON-BLOCKING CALL
  if (frames > 0) {
    for (int i = 0; i < frames; i++) {
      int16_t sample      = generateSample();
      audioBuf[i * 2]     = sample; // left
      audioBuf[i * 2 + 1] = sample; // right (mono duplicated)
    }
    // write(buf, len) where len is bytes — does not block
    I2S.write((uint8_t*)audioBuf, frames * 2 * sizeof(int16_t));
  }

  // 3. USE ALL REMAINING CPU TIME FOR SENSOR WORK
  // Each loop() call gets one sensor step. Because the I2S write no longer
  // blocks, this runs far more often, giving sensors plenty of service time.
  updateSensorsStep();
}

