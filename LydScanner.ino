//Gruppemedlemer: Tallak Lippe, Bertine Hol Meling, Helene Eidal og Runa Raastad
//Claude og ChatGPT ble brukt under utviklingen av denne koden

#include <I2S.h>
#include <math.h>

#define TABLE_SIZE 256 // Size of precomputed sin table
#define NUM_HARMONICS 64 //Number of sensors, and number of harmonizing frequencies

// ---------------- SENSOR STATE ----------------
int sensorValues[64];
int currentMuxAddress = 0;
int muxInputPins[4] = {A0, A1, A2, A3};
int addressPins[4] = {10, 11, 12, 13};

//For calibration
int sensorMin[64];
int sensorMax[64];
int sensorRange[64]; // Precomputed ranges for fast integer mapping
 
// ---------------- AUDIO STATE ----------------
uint16_t basePhase = 0; 
uint16_t basePhaseIncrement;

const int baseFrequency = 1;
const int sampleRate = 8000;

//Precomputed
int16_t sineTable[TABLE_SIZE];
uint16_t harmonicMultipliers[64];
uint16_t phaseOffsets[NUM_HARMONICS];

//Continously changing
uint8_t amplitude[NUM_HARMONICS];

// ---------------- SETUP ----------------
void setup() {
  Serial.begin(9600);

  //Setup audio
  basePhaseIncrement = (uint32_t)baseFrequency * 65536UL / sampleRate;
  computeSineTable();
  startI2SAudio();
  computePowerCurveHarmonicMultipliers();
  computePhaseOffsets();

  //Setup sensors
  for (int i = 0; i < 4; i++) {
    pinMode(addressPins[i], OUTPUT);
  } 
  setMuxAddress(0);
  calibrate();
}



// ---------------- AUDIO ----------------
void computeSineTable() {
  for (int i = 0; i < TABLE_SIZE; i++) {
    float a = (2.0 * PI * i) / TABLE_SIZE;
    sineTable[i] = (int16_t)(sin(a) * 32767);
  }
}

void startI2SAudio() {
  if (!I2S.begin(I2S_PHILIPS_MODE, sampleRate, 16)) {
    Serial.print("Failed to initialize I2S");
    while (1);
  }
}

//Below is a few different ways to distribute the frequencies

void computePianoHarmonicMultipliers() {
    // A1 = 55Hz as lowest note, giving range 55Hz–1976Hz (A1 to B6)
    float lowestFreq = 55.0;
    
    for (int i = 0; i < 64; i++) {
        float freq = lowestFreq * pow(2.0, i / 12.0);
        harmonicMultipliers[i] = (uint16_t)(freq + 0.5); // round to nearest Hz
    }
}

void computeStretchedHarmonicMultipliers() {
    float lowestFreq = 100.0;
    float highestFreq = 1500;
    float stretch = pow(highestFreq / lowestFreq, 1.0 / 63.0); // per-step ratio

    for (int i = 0; i < 64; i++) {
        float freq = lowestFreq * pow(stretch, i);
        harmonicMultipliers[i] = (uint16_t)(freq + 0.5);
    }
}

void computeLinearHarmonicMultipliers() {
    uint16_t lowFreq  = 50;
    uint16_t highFreq = 3500;

    for (int i = 0; i < 64; i++) {
        harmonicMultipliers[i] = lowFreq + i * (highFreq - lowFreq) / 63;
    }
}

//This frequency distribution is a mix of logarithmic and linear distribution
void computePowerCurveHarmonicMultipliers() {
    uint16_t lowFreq  = 100;
    uint16_t highFreq = 3500;
    float gamma = 1.0; // 1.0 = linear, higher = more logarithmic

    for (int i = 0; i < 64; i++) {
        float t = pow((float)i / 63.0, gamma);
        harmonicMultipliers[i] = (uint16_t)(lowFreq + t * (highFreq - lowFreq) + 0.5);
    }
}

//All harmonics are offset by a random amount to avoid periodic positive interference causing clipping and artifacts
void computePhaseOffsets() {
    randomSeed(analogRead(A5)); // floating pin for seed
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

// ---------------- CALIBRATION ----------------


void readAllSensors(int values[64]) {
  for (int address = 0; address < 16; address++) {
    setMuxAddress(address);
    for (int pin = 0; pin < 4; pin++) {
      int index = address + pin * 16;
      values[index] = analogRead(muxInputPins[pin]);
    }
  }
}

void playCalibrationTone(int durationMs) {
  // Simple blocking tone using I2S — just a mid-range sine at harmonic 440Hz
  // Used only during setup so blocking is fine
  uint16_t phase = 0;
  uint16_t phaseInc = (uint32_t)440 * 65536UL / sampleRate;
  int totalSamples = (long)sampleRate * durationMs / 1000;

  for (int s = 0; s < totalSamples; s++) {
    int16_t sample = sineTable[phase >> 8];
    // Write blocking — fine during calibration
    while (!I2S.availableForWrite());
    I2S.write(sample);
    I2S.write(sample);
    phase += phaseInc;
  }
}

void calibrate() {
  // Step 1: read minimums (sensors at rest)
  readAllSensors(sensorMin);

  // Step 2: play tone to signal that sensors should be covered with paper
  playCalibrationTone(3000);

  // Step 3: read maximums (sensors covered)
  readAllSensors(sensorMax);

  // Step 4: precompute ranges and raise the zero point, guard against division by zero
  for (int i = 0; i < 64; i++) {
    int range = sensorMax[i] - sensorMin[i];
    range = (range > 0) ? range : 1;
    // Raise the zero point by 30% of range to mask noise
    sensorMin[i] += (range * 30) / 100;
    // Recompute range to match the new minimum
    range = sensorMax[i] - sensorMin[i];
    sensorRange[i] = (range > 0) ? range : 1;
  }
}

// ---------------- AMPLITUDE UPDATE ----------------
// Maps a single sensor reading to amplitude, based on calibrated values, and applies IIR smoothing.

void updateAmplitude(int index, int sensorValue) {
  uint8_t target;

  int adjusted = sensorValue - sensorMin[index];

  if (adjusted <= 0) {
    target = 0;
  } else {
    // Map sensorMin–sensorMax → 0–255, integer only
    int32_t scaled = ((int32_t)adjusted * 255) / sensorRange[index];
    target = (uint8_t)(scaled > 255 ? 255 : scaled);

    // Frequency boost for lower notes
    int32_t boosted = ((int32_t)target * harmonicMultipliers[63]) / harmonicMultipliers[index];
    target = (uint8_t)(boosted > 255 ? 255 : boosted);
  }

  //Averaging current and last value to smooth the signal
  amplitude[index] = (uint8_t)(((uint16_t)amplitude[index] * 1 + target) >> 1);
}



// ---------------- SENSOR STEP ----------------

//Reads the four sensors on the same mux address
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