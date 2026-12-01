// Phys 39 Module 8 - Angstrom sinusoidal TEC control.
//
// A0 is the TEC-base thermistor; A1-A5 are rod thermistors T1-T5.
// Pin 9 heats and pin 11 cools. Never energize both H-bridge inputs.
//
// Serial commands from the Module 8 GUI:
//   SET MODE MANUAL|DIAG_SINE|DIAG_HEAT|OPEN|P|PI
//   SET PWM <0-255> DIR HEAT|COOL
//   SETPOINT <temperature_C>
//   SET KP <PWM_per_C>
//   SET KI <PWM_per_C_s>
//   SET SINE <center_C> <amplitude_C> <period_ms>
//   SET DIAG <center_C> <amplitude_C> <period_ms>
//   SINE OFF
//   RESET INTEGRAL
//   RESET SAFETY
//   STOP
//
// DATA record field order (one CSV record per acquisition):
// DATA,elapsed_ms,state,mode,run_segment,waveform_active,ta_C,tb_C,ua_pwm,
// ub_pwm,period_ms,ambient_C,setpoint_C,feedforward_pwm,tec_C,t1_C,t2_C,
// t3_C,t4_C,t5_C,raw_command_pwm,cooling_ratio,applied_signed_pwm,safety,
// kp_pwm_per_C,ki_pwm_per_C_s.
// Ta/Tb are the requested temperature center/amplitude; ua/ub are the
// resulting PWM offset/amplitude for raw diagnostic modes and zero otherwise.
// DIAG_SINE applies u=ub*sin(omega*t), with Ta set to ambient. DIAG_HEAT
// applies u=ua+ub*sin(omega*t), with ua=(Ta-ambient)/chi_heat and
// ub=Tb/chi_heat. A new schedule starts at zero phase; an active period
// update preserves the instantaneous phase. The final safety field
// is 1 when the TEC reading is in range and the latch is clear; otherwise 0.
// In OPEN/P/PI, negative raw controller commands are multiplied by
// chi_heat/chi_cool before PWM saturation. Diagnostic modes use their signed
// raw waveform directly, without that cooling compensation.
//
// Signed PWM is positive for heat, negative for cool. Susceptibility
// measurements supplied for this setup are chi_heat=0.502 and chi_cool=0.152
// degrees C per PWM count. Corrected-mode feedforward inverts the corresponding
// measured-slope lookup by linear interpolation. Raw diagnostic modes bypass
// cooling compensation. Replace these points with measured curve samples if a
// nonlinear steady-state curve becomes available.

#include <stdlib.h>

const uint8_t THERMISTOR_PINS[] = {A0, A1, A2, A3, A4, A5};
const uint8_t THERMISTOR_COUNT =
    sizeof(THERMISTOR_PINS) / sizeof(THERMISTOR_PINS[0]);
const uint8_t HEAT_ACTIVE_PIN = 9;
const uint8_t COOL_ACTIVE_PIN = 11;

const uint16_t ADC_SAMPLES = 1000;
const unsigned long PRINT_INTERVAL_MS = 200;
const float SERIES_RESISTOR = 100000.0;
const float NOMINAL_RESISTANCE = 100000.0;
const float NOMINAL_TEMPERATURE_C = 25.0;
const float BETA_COEFFICIENT = 4540.0;
const float ADC_MAX = 1023.0;
const float MIN_COMMAND_TEMPERATURE_C = -10.0;
const float MAX_SAFE_TEMPERATURE_C = 60.0;
const int MAX_PWM = 255;
const unsigned long MIN_SINE_PERIOD_MS = 100000UL;
const unsigned long MAX_SINE_PERIOD_MS = 3600000UL;

const float CHI_HEAT_C_PER_PWM = 0.502;
const float CHI_COOL_C_PER_PWM = 0.152;
const float COOLING_COMPENSATION_RATIO =
    CHI_HEAT_C_PER_PWM / CHI_COOL_C_PER_PWM;

struct CurvePoint {
  float temperatureRiseC;
  float pwm;
};

const CurvePoint HEATING_CURVE[] = {
    {0.0, 0.0},
    {CHI_HEAT_C_PER_PWM * MAX_PWM, (float)MAX_PWM},
};
const CurvePoint COOLING_CURVE[] = {
    {0.0, 0.0},
    {CHI_COOL_C_PER_PWM * MAX_PWM, (float)MAX_PWM},
};

enum ControlMode {
  MODE_MANUAL,
  MODE_DIAG_SINE,
  MODE_DIAG_HEAT,
  MODE_OPEN,
  MODE_P,
  MODE_PI
};

ControlMode controlMode = MODE_MANUAL;
bool controlEnabled = false;
bool safetyLatched = false;
bool scheduleEnabled = false;
bool currentIsHeat = true;
int currentPwm = 0;
int appliedSignedPwm = 0;
float rawControllerCommand = 0.0;
float feedforwardCommand = 0.0;
float diagnosticOffsetPwm = 0.0;
float diagnosticAmplitudePwm = 0.0;
float currentSetpointC = 33.0;
// Capture the first in-range, unpowered TEC reading as the room reference for
// susceptibility-based feedforward and the diagnostic heating waveform.
float ambientReferenceC = 25.0;
bool ambientReferenceCaptured = false;
// Lab 9 initial trial: Ta=40 C, Tb=16 C, period=100 s.
float sineCenterC = 40.0;
float sineAmplitudeC = 16.0;
unsigned long sinePeriodMs = 100000UL;
unsigned long sineStartMs = 0;
float sinePhaseOffsetRad = 0.0;
unsigned long runSegment = 0;
unsigned long startTime = 0;
unsigned long lastSampleMs = 0;
unsigned long lastControllerMs = 0;
float integralErrorCSeconds = 0.0;
float kpPwmPerC = 10.0;
float kiPwmPerCS = 5.0;
float lastTecTemperatureC = NAN;

String commandBuffer;

void handleCommand(String line);
void processSerialInput();

float readTemperatureC(uint8_t thermistorPin) {
  long sum = 0;
  for (uint16_t i = 0; i < ADC_SAMPLES; i++) {
    sum += analogRead(thermistorPin);
    delayMicroseconds(200);
    // Keep the command ring buffer drained during the long averaging window.
    if (i % 20 == 19) {
      processSerialInput();
    }
  }

  const float adc = sum / (float)ADC_SAMPLES;
  if (adc <= 0.0 || adc >= ADC_MAX) {
    return NAN;
  }

  const float resistance = SERIES_RESISTOR * adc / (ADC_MAX - adc);
  float steinhart = resistance / NOMINAL_RESISTANCE;
  steinhart = log(steinhart) / BETA_COEFFICIENT;
  steinhart += 1.0 / (NOMINAL_TEMPERATURE_C + 273.15);
  return 1.0 / steinhart - 273.15;
}

bool parseFiniteFloat(String token, float &value) {
  token.trim();
  if (token.length() == 0) {
    return false;
  }

  char *end = NULL;
  const char *start = token.c_str();
  const float parsed = strtod(start, &end);
  if (end == start || *end != '\0' || !isfinite(parsed)) {
    return false;
  }
  value = parsed;
  return true;
}

bool isSafeTemperature(float temperatureC) {
  return isfinite(temperatureC) && temperatureC <= MAX_SAFE_TEMPERATURE_C;
}

void zeroOutput() {
  currentPwm = 0;
  appliedSignedPwm = 0;
  analogWrite(HEAT_ACTIVE_PIN, 0);
  analogWrite(COOL_ACTIVE_PIN, 0);
  digitalWrite(HEAT_ACTIVE_PIN, LOW);
  digitalWrite(COOL_ACTIVE_PIN, LOW);
}

void stopControl() {
  controlEnabled = false;
  scheduleEnabled = false;
  zeroOutput();
}

void applySignedOutput(float signedPwm) {
  int bounded = (int)round(signedPwm);
  bounded = constrain(bounded, -MAX_PWM, MAX_PWM);
  if (safetyLatched || !controlEnabled) {
    bounded = 0;
  }

  // De-energize both sides before changing direction.
  analogWrite(HEAT_ACTIVE_PIN, 0);
  analogWrite(COOL_ACTIVE_PIN, 0);
  digitalWrite(HEAT_ACTIVE_PIN, LOW);
  digitalWrite(COOL_ACTIVE_PIN, LOW);

  appliedSignedPwm = bounded;
  currentPwm = abs(bounded);
  if (bounded > 0) {
    currentIsHeat = true;
    analogWrite(HEAT_ACTIVE_PIN, currentPwm);
  } else if (bounded < 0) {
    currentIsHeat = false;
    analogWrite(COOL_ACTIVE_PIN, currentPwm);
  }
}

float invertCurve(const CurvePoint *curve, size_t count, float temperatureRiseC) {
  if (temperatureRiseC <= curve[0].temperatureRiseC) {
    return curve[0].pwm;
  }

  for (size_t i = 1; i < count; i++) {
    if (temperatureRiseC <= curve[i].temperatureRiseC) {
      const float x0 = curve[i - 1].temperatureRiseC;
      const float x1 = curve[i].temperatureRiseC;
      const float y0 = curve[i - 1].pwm;
      const float y1 = curve[i].pwm;
      const float fraction = (temperatureRiseC - x0) / (x1 - x0);
      return y0 + fraction * (y1 - y0);
    }
  }
  return curve[count - 1].pwm;
}

float calculateFeedforward(float setpointC) {
  const float temperatureRiseC = setpointC - ambientReferenceC;
  if (temperatureRiseC >= 0.0) {
    return invertCurve(
        HEATING_CURVE,
        sizeof(HEATING_CURVE) / sizeof(HEATING_CURVE[0]),
        temperatureRiseC);
  }
  return -invertCurve(
      COOLING_CURVE,
      sizeof(COOLING_CURVE) / sizeof(COOLING_CURVE[0]),
      -temperatureRiseC);
}

float sinusoidPhase(unsigned long nowMs) {
  const unsigned long elapsedMs = nowMs - sineStartMs;
  float phase = sinePhaseOffsetRad +
                6.28318530718 * (elapsedMs % sinePeriodMs) /
                    (float)sinePeriodMs;
  if (phase >= 6.28318530718) {
    phase -= 6.28318530718;
  }
  return phase;
}

float calculateSetpoint(unsigned long nowMs) {
  if (!scheduleEnabled) {
    return currentSetpointC;
  }

  return sineCenterC + sineAmplitudeC * sin(sinusoidPhase(nowMs));
}

float calculateSignedControllerCommand(float errorC, float elapsedSeconds) {
  const float priorIntegral = integralErrorCSeconds;
  float candidateIntegral = priorIntegral;
  if (controlMode == MODE_PI) {
    candidateIntegral += errorC * elapsedSeconds;
  }

  float candidateRaw = kpPwmPerC * errorC;
  if (controlMode == MODE_PI) {
    candidateRaw += kiPwmPerCS * candidateIntegral;
  }

  float candidateApplied = candidateRaw;
  if (candidateApplied < 0.0) {
    candidateApplied *= COOLING_COMPENSATION_RATIO;
  }

  const bool saturatingFurther =
      (candidateApplied > MAX_PWM && errorC > 0.0) ||
      (candidateApplied < -MAX_PWM && errorC < 0.0);
  if (controlMode == MODE_PI && saturatingFurther) {
    candidateIntegral = priorIntegral;
    candidateRaw = kpPwmPerC * errorC + kiPwmPerCS * candidateIntegral;
  } else if (controlMode == MODE_PI) {
    integralErrorCSeconds = candidateIntegral;
  }

  return candidateRaw;
}

void calculateAndApply(float tecTemperatureC, unsigned long nowMs,
                       float &setpointC) {
  setpointC = calculateSetpoint(nowMs);
  if (controlMode == MODE_DIAG_SINE || controlMode == MODE_DIAG_HEAT) {
    feedforwardCommand = 0.0;
  } else {
    feedforwardCommand = calculateFeedforward(setpointC);
  }
  rawControllerCommand = 0.0;

  if (!controlEnabled || safetyLatched) {
    applySignedOutput(0.0);
    return;
  }

  float signedCommand = 0.0;
  if (controlMode == MODE_MANUAL) {
    signedCommand = currentIsHeat ? currentPwm : -currentPwm;
    rawControllerCommand = signedCommand;
  } else if (controlMode == MODE_DIAG_SINE ||
             controlMode == MODE_DIAG_HEAT) {
    if (scheduleEnabled) {
      const float phase = sinusoidPhase(nowMs);
      signedCommand = diagnosticOffsetPwm +
                      diagnosticAmplitudePwm * sin(phase);
    }
    rawControllerCommand = signedCommand;
  } else if (controlMode == MODE_OPEN) {
    signedCommand = feedforwardCommand;
    rawControllerCommand = feedforwardCommand;
  } else if (isfinite(tecTemperatureC)) {
    const float elapsedSeconds =
        (nowMs - lastControllerMs) / 1000.0;
    rawControllerCommand = calculateSignedControllerCommand(
        setpointC - tecTemperatureC, elapsedSeconds);
    signedCommand = rawControllerCommand;
    if (signedCommand < 0.0) {
      signedCommand *= COOLING_COMPENSATION_RATIO;
    }
  }

  lastControllerMs = nowMs;
  applySignedOutput(signedCommand);
}

bool parseCommandTokens(String line, String tokens[], uint8_t expectedCount) {
  line.trim();
  uint8_t count = 0;
  while (line.length() > 0 && count < expectedCount) {
    const int separator = line.indexOf(' ');
    if (separator < 0) {
      tokens[count++] = line;
      line = "";
    } else {
      tokens[count++] = line.substring(0, separator);
      line = line.substring(separator + 1);
      line.trim();
    }
  }
  return count == expectedCount && line.length() == 0;
}

void handleCommand(String line) {
  line.trim();
  if (line.length() == 0) {
    return;
  }
  line.toUpperCase();

  if (line == "STOP") {
    stopControl();
    return;
  }
  if (line == "SINE OFF") {
    if (controlMode == MODE_DIAG_SINE || controlMode == MODE_DIAG_HEAT) {
      stopControl();
    } else {
      scheduleEnabled = false;
    }
    return;
  }
  if (line == "RESET INTEGRAL") {
    integralErrorCSeconds = 0.0;
    return;
  }
  if (line == "RESET SAFETY") {
    if (isSafeTemperature(lastTecTemperatureC)) {
      safetyLatched = false;
      controlEnabled =
          controlMode != MODE_MANUAL &&
          ((controlMode != MODE_DIAG_SINE && controlMode != MODE_DIAG_HEAT) ||
           scheduleEnabled);
      integralErrorCSeconds = 0.0;
    }
    return;
  }

  if (line.startsWith("SET MODE ")) {
    const String requestedMode = line.substring(9);
    if (requestedMode == "MANUAL") {
      if (controlMode != MODE_MANUAL) {
        runSegment++;
      }
      controlMode = MODE_MANUAL;
      controlEnabled = false;
      scheduleEnabled = false;
      integralErrorCSeconds = 0.0;
      zeroOutput();
    } else if (requestedMode == "DIAG_SINE" ||
               requestedMode == "DIAG_HEAT" || requestedMode == "OPEN" ||
               requestedMode == "P" || requestedMode == "PI") {
      if (requestedMode == "DIAG_SINE") {
        controlMode = MODE_DIAG_SINE;
      } else if (requestedMode == "DIAG_HEAT") {
        controlMode = MODE_DIAG_HEAT;
      } else if (requestedMode == "OPEN") {
        controlMode = MODE_OPEN;
      } else if (requestedMode == "P") {
        controlMode = MODE_P;
      } else {
        controlMode = MODE_PI;
      }
      zeroOutput();
      scheduleEnabled = false;
      diagnosticOffsetPwm = 0.0;
      diagnosticAmplitudePwm = 0.0;
      controlEnabled = true;
      if (controlMode == MODE_DIAG_SINE || controlMode == MODE_DIAG_HEAT) {
        controlEnabled = false;
        sineCenterC =
            controlMode == MODE_DIAG_SINE ? ambientReferenceC : 40.0;
        sineAmplitudeC = 0.0;
      }
      integralErrorCSeconds = 0.0;
      lastControllerMs = millis();
      runSegment++;
    } else {
      stopControl();
    }
    return;
  }

  if (line.startsWith("SETPOINT ")) {
    float value;
    if (parseFiniteFloat(line.substring(9), value) &&
        value >= MIN_COMMAND_TEMPERATURE_C &&
        value <= MAX_SAFE_TEMPERATURE_C) {
      if (currentSetpointC != value) {
        currentSetpointC = value;
        runSegment++;
      }
    } else {
      stopControl();
    }
    return;
  }

  if (line.startsWith("SET KP ") || line.startsWith("SET KI ")) {
    float value;
    const bool isKp = line.startsWith("SET KP ");
    if (parseFiniteFloat(line.substring(7), value) &&
        value >= 0.0 && value <= 100.0) {
      if (isKp) {
        kpPwmPerC = value;
      } else {
        kiPwmPerCS = value;
      }
    } else {
      stopControl();
    }
    return;
  }

  if (line.startsWith("SET SINE ")) {
    if (controlMode == MODE_MANUAL || controlMode == MODE_DIAG_SINE ||
        controlMode == MODE_DIAG_HEAT) {
      stopControl();
      return;
    }
    String values = line.substring(9);
    float centerC;
    float amplitudeC;
    String tokens[3];
    if (!parseCommandTokens(values, tokens, 3) ||
        !parseFiniteFloat(tokens[0], centerC) ||
        !parseFiniteFloat(tokens[1], amplitudeC)) {
      stopControl();
      return;
    }

    char *end = NULL;
    const unsigned long periodMs = strtoul(tokens[2].c_str(), &end, 10);
    if (end == tokens[2].c_str() || *end != '\0' ||
        periodMs < MIN_SINE_PERIOD_MS || periodMs > MAX_SINE_PERIOD_MS ||
        centerC - fabs(amplitudeC) < MIN_COMMAND_TEMPERATURE_C ||
        centerC + fabs(amplitudeC) > MAX_SAFE_TEMPERATURE_C) {
      stopControl();
      return;
    }

    const unsigned long nowMs = millis();
    const float phaseOffset =
        scheduleEnabled ? sinusoidPhase(nowMs) : 0.0;
    sineCenterC = centerC;
    sineAmplitudeC = amplitudeC;
    sinePeriodMs = periodMs;
    sineStartMs = nowMs;
    sinePhaseOffsetRad = phaseOffset;
    lastControllerMs = sineStartMs;
    integralErrorCSeconds = 0.0;
    scheduleEnabled = true;
    runSegment++;
    return;
  }

  if (line.startsWith("SET DIAG ")) {
    if (controlMode != MODE_DIAG_SINE && controlMode != MODE_DIAG_HEAT) {
      stopControl();
      return;
    }
    String values = line.substring(9);
    float centerC;
    float amplitudeC;
    String tokens[3];
    if (!parseCommandTokens(values, tokens, 3) ||
        !parseFiniteFloat(tokens[0], centerC) ||
        !parseFiniteFloat(tokens[1], amplitudeC)) {
      stopControl();
      return;
    }

    char *end = NULL;
    const unsigned long periodMs = strtoul(tokens[2].c_str(), &end, 10);
    if (end == tokens[2].c_str() || *end != '\0' ||
        periodMs < MIN_SINE_PERIOD_MS || periodMs > MAX_SINE_PERIOD_MS ||
        amplitudeC <= 0.0) {
      stopControl();
      return;
    }

    if (controlMode == MODE_DIAG_SINE) {
      centerC = ambientReferenceC;
      diagnosticOffsetPwm = 0.0;
      diagnosticAmplitudePwm = amplitudeC / CHI_HEAT_C_PER_PWM;
      // The measured TEC temperature remains subject to the safety latch.
      if (diagnosticAmplitudePwm > MAX_PWM) {
        stopControl();
        return;
      }
    } else {
      const float requestedOffsetPwm =
          (centerC - ambientReferenceC) / CHI_HEAT_C_PER_PWM;
      const float requestedAmplitudePwm =
          amplitudeC / CHI_HEAT_C_PER_PWM;
      if (centerC - amplitudeC < MIN_COMMAND_TEMPERATURE_C ||
          centerC + amplitudeC > MAX_SAFE_TEMPERATURE_C ||
          centerC - amplitudeC <= ambientReferenceC ||
          requestedOffsetPwm <= requestedAmplitudePwm ||
          requestedAmplitudePwm <= 0.0 ||
          requestedOffsetPwm + requestedAmplitudePwm > MAX_PWM) {
        stopControl();
        return;
      }
      diagnosticOffsetPwm = requestedOffsetPwm;
      diagnosticAmplitudePwm = requestedAmplitudePwm;
    }

    const unsigned long nowMs = millis();
    const float phaseOffset =
        scheduleEnabled ? sinusoidPhase(nowMs) : 0.0;
    sineCenterC = centerC;
    sineAmplitudeC = amplitudeC;
    sinePeriodMs = periodMs;
    sineStartMs = nowMs;
    sinePhaseOffsetRad = phaseOffset;
    lastControllerMs = sineStartMs;
    integralErrorCSeconds = 0.0;
    scheduleEnabled = true;
    controlEnabled = true;
    runSegment++;
    return;
  }

  if (line.startsWith("SET PWM ")) {
    if (controlMode != MODE_MANUAL) {
      stopControl();
      return;
    }
    String tokens[5];
    if (!parseCommandTokens(line, tokens, 5) || tokens[0] != "SET" ||
        tokens[1] != "PWM" || tokens[3] != "DIR" ||
        (tokens[4] != "HEAT" && tokens[4] != "COOL")) {
      stopControl();
      return;
    }

    bool digitsOnly = tokens[2].length() > 0;
    for (size_t i = 0; i < tokens[2].length(); i++) {
      if (tokens[2].c_str()[i] < '0' || tokens[2].c_str()[i] > '9') {
        digitsOnly = false;
        break;
      }
    }
    char *end = NULL;
    long pwm = strtol(tokens[2].c_str(), &end, 10);
    if (!digitsOnly || end == tokens[2].c_str() || *end != '\0') {
      stopControl();
      return;
    }
    if (pwm > MAX_PWM) {
      pwm = MAX_PWM;
    }
    if (pwm > 0 &&
        (safetyLatched || !isSafeTemperature(lastTecTemperatureC))) {
      stopControl();
      return;
    }
    currentIsHeat = tokens[4] == "HEAT";
    currentPwm = (int)pwm;
    controlEnabled = true;
    applySignedOutput(currentIsHeat ? currentPwm : -currentPwm);
    return;
  }

  stopControl();
}

void processSerialInput() {
  while (Serial.available() > 0) {
    const char character = (char)Serial.read();
    if (character == '\n' || character == '\r') {
      if (commandBuffer.length() > 0) {
        handleCommand(commandBuffer);
        commandBuffer = "";
      }
    } else if (commandBuffer.length() < 96) {
      commandBuffer += character;
    } else {
      commandBuffer = "";
      stopControl();
    }
  }
}

void printDataRecord(unsigned long nowMs, float setpointC,
                     const float temperaturesC[]) {
  const bool safe = isSafeTemperature(temperaturesC[0]) && !safetyLatched;
  const char *state = safetyLatched ? "SAFETY"
                      : !controlEnabled ? "STOPPED"
                      : controlMode == MODE_MANUAL ? "MANUAL"
                                                   : "RUNNING";

  Serial.print("DATA,");
  Serial.print(nowMs - startTime);
  Serial.print(',');
  Serial.print(state);
  Serial.print(',');
  switch (controlMode) {
    case MODE_MANUAL: Serial.print("MANUAL"); break;
    case MODE_DIAG_SINE: Serial.print("DIAG_SINE"); break;
    case MODE_DIAG_HEAT: Serial.print("DIAG_HEAT"); break;
    case MODE_OPEN: Serial.print("OPEN"); break;
    case MODE_P: Serial.print("P"); break;
    case MODE_PI: Serial.print("PI"); break;
  }
  Serial.print(',');
  Serial.print(runSegment);
  Serial.print(',');
  Serial.print(scheduleEnabled ? 1 : 0);
  Serial.print(',');
  Serial.print(sineCenterC, 2);
  Serial.print(',');
  Serial.print(sineAmplitudeC, 2);
  Serial.print(',');
  Serial.print(diagnosticOffsetPwm, 2);
  Serial.print(',');
  Serial.print(diagnosticAmplitudePwm, 2);
  Serial.print(',');
  Serial.print(sinePeriodMs);
  Serial.print(',');
  Serial.print(ambientReferenceC, 2);
  Serial.print(',');
  Serial.print(setpointC, 2);
  Serial.print(',');
  Serial.print(feedforwardCommand, 2);
  for (uint8_t channel = 0; channel < THERMISTOR_COUNT; channel++) {
    Serial.print(',');
    if (isfinite(temperaturesC[channel])) {
      Serial.print(temperaturesC[channel], 2);
    } else {
      Serial.print("nan");
    }
  }
  Serial.print(',');
  Serial.print(rawControllerCommand, 2);
  Serial.print(',');
  Serial.print(COOLING_COMPENSATION_RATIO, 5);
  Serial.print(',');
  Serial.print(appliedSignedPwm);
  Serial.print(',');
  Serial.print(safe ? 1 : 0);
  Serial.print(',');
  Serial.print(kpPwmPerC, 3);
  Serial.print(',');
  Serial.println(kiPwmPerCS, 5);
}

void setup() {
  pinMode(HEAT_ACTIVE_PIN, OUTPUT);
  pinMode(COOL_ACTIVE_PIN, OUTPUT);
  zeroOutput();
  Serial.begin(9600);
  startTime = millis();
  lastSampleMs = startTime;
  lastControllerMs = startTime;
  commandBuffer.reserve(96);
}

void loop() {
  processSerialInput();

  const unsigned long nowMs = millis();
  if (nowMs - lastSampleMs < PRINT_INTERVAL_MS) {
    return;
  }
  lastSampleMs = nowMs;

  float temperaturesC[THERMISTOR_COUNT];
  for (uint8_t channel = 0; channel < THERMISTOR_COUNT; channel++) {
    temperaturesC[channel] = readTemperatureC(THERMISTOR_PINS[channel]);
    if (channel == 0) {
      lastTecTemperatureC = temperaturesC[0];
      if (!isSafeTemperature(lastTecTemperatureC)) {
        safetyLatched = true;
        controlEnabled = false;
        integralErrorCSeconds = 0.0;
        zeroOutput();
      } else if (!ambientReferenceCaptured) {
        ambientReferenceC = lastTecTemperatureC;
        ambientReferenceCaptured = true;
      }
    }
  }

  float setpointC;
  calculateAndApply(lastTecTemperatureC, millis(), setpointC);
  printDataRecord(millis(), setpointC, temperaturesC);
}
