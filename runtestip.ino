#include <Arduino.h>

// ===============================================
// ECG MONITORING SYSTEM - MEDICAL GRADE
// ===============================================

// Pin Configuration
#define ECG_PIN 34        // AD8232 OUTPUT (ADC1_CH6)
#define LO_PLUS 32        // AD8232 LO+ (Lead Off Detection)
#define LO_MINUS 33       // AD8232 LO- (Lead Off Detection)
#define LED_STATUS 2      // Status LED
#define BUZZER_PIN 4      // Alert buzzer (optional)

// Sampling Configuration
const int SAMPLE_RATE_HZ = 500;           // 500 Hz sampling rate
const int SAMPLE_INTERVAL_MS = 1000 / SAMPLE_RATE_HZ;  // 2ms
const int ADC_RESOLUTION = 4096;          // 12-bit ADC (ESP32)
const float ADC_VOLTAGE = 3.3;            // Reference voltage

// Digital Filter Parameters
const int MOVING_AVG_WINDOW = 4;          // Moving average window
const int MEDIAN_WINDOW = 5;              // Median filter window
const float HIGHPASS_ALPHA = 0.996;      // High-pass filter coefficient (0.25 Hz cutoff)
const float LOWPASS_ALPHA = 0.75;        // Low-pass filter coefficient (150 Hz cutoff)

// R-Peak Detection Parameters
const int PEAK_DETECTION_WINDOW = 50;    // 100ms window at 500Hz
const float PEAK_THRESHOLD_RATIO = 0.3;  // 60% of recent peak average
const int MIN_RR_INTERVAL = 200;         // Minimum 300ms between R-peaks (200 BPM max)
const int MAX_RR_INTERVAL = 1500;        // Maximum 1.5s between R-peaks (40 BPM min)

// Quality Assessment
const int SIGNAL_QUALITY_WINDOW = 500;   // Reduced from 1000 for faster response
const float MIN_SIGNAL_AMPLITUDE = 10;   // Reduced from 50 for more sensitive detection
const float MAX_NOISE_RATIO = 0.3;       // Maximum acceptable noise ratio

// Data Buffers
int rawBuffer[MOVING_AVG_WINDOW];
int medianBuffer[MEDIAN_WINDOW];
float filteredBuffer[PEAK_DETECTION_WINDOW];
unsigned long rrIntervals[10];            // Store last 10 RR intervals

// Filter Variables
int bufferIndex = 0;
int medianIndex = 0;
int filteredIndex = 0;
int rrIndex = 0;
float highpassPrev = 0;
float lowpassPrev = 0;
float dcOffset = 0;

// Peak Detection Variables
float recentPeakAverage = 0;
unsigned long lastRPeakTime = 0;
bool peakDetected = false;
int heartRate = 0;
int heartRateVariability = 0;

// Signal Quality Variables
float signalQuality = 0;
bool leadOffDetected = false;
unsigned long lastLeadOffCheck = 0;

// Status Variables
unsigned long lastSample = 0;
unsigned long lastHeartRateUpdate = 0;
unsigned long lastStatusUpdate = 0;
bool systemInitialized = false;

void setup() {
  Serial.begin(115200);
  
  // Pin Configuration
  pinMode(ECG_PIN, INPUT);
  pinMode(LO_PLUS, INPUT);
  pinMode(LO_MINUS, INPUT);
  pinMode(LED_STATUS, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  
  // ADC Configuration for better precision
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);  // Full range 0-3.3V
  
  // Initialize buffers
  initializeBuffers();
  
  Serial.println("=== Medical Grade ECG Monitor ===");
  Serial.println("Initializing system...");
  
  // Test ADC reading
  Serial.println("Testing ADC...");
  for(int i = 0; i < 10; i++) {
    int testRead = analogRead(ECG_PIN);
    Serial.print("ADC Test ");
    Serial.print(i);
    Serial.print(": ");
    Serial.println(testRead);
    delay(100);
  }
  
  delay(2000);  // Allow sensor stabilization
  
  // Calibrate DC offset
  calibrateDCOffset();
  
  systemInitialized = true;
  Serial.println("System ready!");
  Serial.println("Format: Timestamp(ms),Raw,Filtered,HR,HRV,Quality,Status");
}

void loop() {
  unsigned long currentTime = millis();
  
  // Sample at precise intervals
  if (currentTime - lastSample >= SAMPLE_INTERVAL_MS) {
    lastSample = currentTime;
    
    // Check lead connection
    checkLeadConnection();
    
    if (!leadOffDetected) {
      // Read and process ECG signal
      int rawValue = analogRead(ECG_PIN);
      float processedValue = processECGSignal(rawValue);
      
      // Detect R-peaks and calculate heart rate
      if (detectRPeak(processedValue, currentTime)) {
        calculateHeartRate(currentTime);
      }
      
      // Assess signal quality
      assessSignalQuality(processedValue);
      
      // Output data
      outputData(currentTime, rawValue, processedValue);
      
    } else {
      Serial.println("LEAD_OFF_DETECTED");
    }
    
    // Update status indicators
    updateStatusIndicators(currentTime);
  }
}

void initializeBuffers() {
  for (int i = 0; i < MOVING_AVG_WINDOW; i++) rawBuffer[i] = 0;
  for (int i = 0; i < MEDIAN_WINDOW; i++) medianBuffer[i] = 0;
  for (int i = 0; i < PEAK_DETECTION_WINDOW; i++) filteredBuffer[i] = 0;
  for (int i = 0; i < 10; i++) rrIntervals[i] = 0;
}

void calibrateDCOffset() {
  Serial.println("Calibrating DC offset...");
  long sum = 0;
  int samples = 1000;
  int validSamples = 0;
  
  for (int i = 0; i < samples; i++) {
    int reading = analogRead(ECG_PIN);
    if (reading > 0) {  // Only count valid readings
      sum += reading;
      validSamples++;
    }
    delay(2);
  }
  
  if (validSamples > 0) {
    dcOffset = sum / validSamples;
  } else {
    dcOffset = 2048;  // Default to mid-range for 12-bit ADC
    Serial.println("Warning: No valid ADC readings during calibration!");
  }
  
  Serial.print("DC Offset: ");
  Serial.print(dcOffset);
  Serial.print(" (from ");
  Serial.print(validSamples);
  Serial.println(" valid samples)");
}

void checkLeadConnection() {
  unsigned long currentTime = millis();
  
  if (currentTime - lastLeadOffCheck >= 10) {  // Check every 10ms
    lastLeadOffCheck = currentTime;
    
    bool loPlus = digitalRead(LO_PLUS);
    bool loMinus = digitalRead(LO_MINUS);
    
    leadOffDetected = (loPlus == HIGH) || (loMinus == HIGH);
    
    // Debug lead detection
    static unsigned long lastDebugPrint = 0;
    if (currentTime - lastDebugPrint >= 5000) {  // Print every 5 seconds
      lastDebugPrint = currentTime;
      Serial.print("Lead Status - LO+: ");
      Serial.print(loPlus);
      Serial.print(", LO-: ");
      Serial.print(loMinus);
      Serial.print(", Lead Off: ");
      Serial.println(leadOffDetected ? "YES" : "NO");
    }
  }
}

float processECGSignal(int rawValue) {
  // Remove DC offset
  float signal = rawValue - dcOffset;
  
  // Moving average filter (anti-aliasing)
  rawBuffer[bufferIndex] = signal;
  bufferIndex = (bufferIndex + 1) % MOVING_AVG_WINDOW;
  
  long sum = 0;
  for (int i = 0; i < MOVING_AVG_WINDOW; i++) {
    sum += rawBuffer[i];
  }
  float avgValue = sum / MOVING_AVG_WINDOW;
  
  // Median filter (impulse noise removal)
  medianBuffer[medianIndex] = avgValue;
  medianIndex = (medianIndex + 1) % MEDIAN_WINDOW;
  float medianValue = calculateMedian();
  
  // High-pass filter (baseline wander removal, 0.25 Hz)
  float highpassOutput = HIGHPASS_ALPHA * (highpassPrev + medianValue - highpassPrev);
  highpassPrev = medianValue;
  
  // Low-pass filter (high frequency noise removal, 150 Hz)
  float lowpassOutput = LOWPASS_ALPHA * highpassOutput + (1 - LOWPASS_ALPHA) * lowpassPrev;
  lowpassPrev = lowpassOutput;
  
  // Store in circular buffer for peak detection
  filteredBuffer[filteredIndex] = lowpassOutput;
  filteredIndex = (filteredIndex + 1) % PEAK_DETECTION_WINDOW;
  
  return lowpassOutput;
}

float calculateMedian() {
  int temp[MEDIAN_WINDOW];
  for (int i = 0; i < MEDIAN_WINDOW; i++) {
    temp[i] = medianBuffer[i];
  }
  
  // Simple bubble sort for small array
  for (int i = 0; i < MEDIAN_WINDOW - 1; i++) {
    for (int j = 0; j < MEDIAN_WINDOW - i - 1; j++) {
      if (temp[j] > temp[j + 1]) {
        int swap = temp[j];
        temp[j] = temp[j + 1];
        temp[j + 1] = swap;
      }
    }
  }
  
  return temp[MEDIAN_WINDOW / 2];
}

bool detectRPeak(float currentValue, unsigned long currentTime) {
  static float peakBuffer[10] = {0};
  static int peakBufferIndex = 0;
  static bool risingEdge = false;
  static float localMax = 0;
  static unsigned long localMaxTime = 0;
  
  // Update recent peak average
  if (recentPeakAverage == 0) {
    recentPeakAverage = abs(currentValue);
  } else {
    recentPeakAverage = 0.95 * recentPeakAverage + 0.05 * abs(currentValue);
  }
  
  float threshold = recentPeakAverage * PEAK_THRESHOLD_RATIO;
  
  // Peak detection logic
  if (currentValue > threshold && !risingEdge) {
    risingEdge = true;
    localMax = currentValue;
    localMaxTime = currentTime;
  } else if (risingEdge && currentValue > localMax) {
    localMax = currentValue;
    localMaxTime = currentTime;
  } else if (risingEdge && currentValue < localMax * 0.8) {
    // Peak detected
    risingEdge = false;
    
    // Validate RR interval
    unsigned long rrInterval = currentTime - lastRPeakTime;
    
    if (lastRPeakTime > 0 && rrInterval >= MIN_RR_INTERVAL && rrInterval <= MAX_RR_INTERVAL) {
      // Store RR interval
      rrIntervals[rrIndex] = rrInterval;
      rrIndex = (rrIndex + 1) % 10;
      
      // Store peak amplitude
      peakBuffer[peakBufferIndex] = localMax;
      peakBufferIndex = (peakBufferIndex + 1) % 10;
      
      lastRPeakTime = localMaxTime;
      return true;
    } else if (lastRPeakTime == 0) {
      lastRPeakTime = localMaxTime;
    }
  }
  
  return false;
}

void calculateHeartRate(unsigned long currentTime) {
  if (currentTime - lastHeartRateUpdate >= 2000) {  // Update every 2 seconds
    lastHeartRateUpdate = currentTime;
    
    // Calculate average RR interval
    long sumRR = 0;
    int validIntervals = 0;
    
    for (int i = 0; i < 10; i++) {
      if (rrIntervals[i] > 0) {
        sumRR += rrIntervals[i];
        validIntervals++;
      }
    }
    
    if (validIntervals >= 3) {
      float avgRR = sumRR / validIntervals;
      heartRate = 60000.0 / avgRR;  // Convert to BPM
      
      // Calculate HRV (RMSSD)
      float sumSquaredDiff = 0;
      int diffCount = 0;
      
      for (int i = 1; i < 10; i++) {
        if (rrIntervals[i] > 0 && rrIntervals[i-1] > 0) {
          float diff = rrIntervals[i] - rrIntervals[i-1];
          sumSquaredDiff += diff * diff;
          diffCount++;
        }
      }
      
      if (diffCount > 0) {
        heartRateVariability = sqrt(sumSquaredDiff / diffCount);
      }
    }
  }
}

void assessSignalQuality(float currentValue) {
  static float signalSum = 0;
  static float noiseSum = 0;
  static int qualityCounter = 0;
  
  qualityCounter++;
  signalSum += abs(currentValue);
  
  // Simple noise estimation (high frequency components)
  static float prevValue = 0;
  float highFreq = abs(currentValue - prevValue);
  noiseSum += highFreq;
  prevValue = currentValue;
  
  if (qualityCounter >= SIGNAL_QUALITY_WINDOW) {
    float avgSignal = signalSum / qualityCounter;
    float avgNoise = noiseSum / qualityCounter;
    
    // Calculate signal quality (0-100%)
    if (avgSignal > MIN_SIGNAL_AMPLITUDE) {
      float snr = avgSignal / (avgNoise + 1);  // +1 to avoid division by zero
      signalQuality = min(100.0f, snr * 10.0f);   // Scale to 0-100%
    } else {
      signalQuality = 0;
    }
    
    // Reset counters
    signalSum = 0;
    noiseSum = 0;
    qualityCounter = 0;
  }
}

void outputData(unsigned long timestamp, int rawValue, float filteredValue) {
  Serial.print(timestamp);
  Serial.print(",");
  Serial.print(rawValue);
  Serial.print(",");
  Serial.print(filteredValue, 2);
  Serial.print(",");
  Serial.print(heartRate);
  Serial.print(",");
  Serial.print(heartRateVariability);
  Serial.print(",");
  Serial.print(signalQuality, 1);
  Serial.print(",");
  
  // Status indicators
  if (leadOffDetected) {
    Serial.println("LEAD_OFF");
  } else if (signalQuality < 50) {
    Serial.println("POOR_QUALITY");
  } else if (heartRate > 0) {
    Serial.println("NORMAL");
  } else {
    Serial.println("DETECTING");
  }
}

void updateStatusIndicators(unsigned long currentTime) {
  if (currentTime - lastStatusUpdate >= 500) {  // Update every 500ms
    lastStatusUpdate = currentTime;
    
    if (leadOffDetected) {
      // Fast blink for lead off
      digitalWrite(LED_STATUS, (currentTime / 100) % 2);
      tone(BUZZER_PIN, 1000, 50);  // Short beep
    } else if (signalQuality < 30) {
      // Slow blink for poor quality
      digitalWrite(LED_STATUS, (currentTime / 1000) % 2);
    } else {
      // Solid on for good signal
      digitalWrite(LED_STATUS, HIGH);
    }
  }
}