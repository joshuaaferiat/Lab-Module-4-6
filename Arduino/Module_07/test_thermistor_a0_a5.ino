// Read six thermistors connected to analog pins A0-A5.
//
// ASSUMED CIRCUIT
// - 100 kOhm series resistor connected from 5 V to each sensor node.
// - Thermistor connected from the sensor node to GND.
// - A sensor node is connected to its corresponding analog pin.
//
// This is the same voltage-divider direction assumed by the beta equation:
//   Rthermistor = SERIES_RESISTOR * adc / (ADC_MAX - adc)

const uint8_t THERMISTOR_PINS[] = {A0, A1, A2, A3, A4, A5};
const uint8_t CHANNEL_COUNT = sizeof(THERMISTOR_PINS) / sizeof(THERMISTOR_PINS[0]);

const int ADC_SAMPLES = 20;
const unsigned long PRINT_INTERVAL_MS = 1000;
const float ADC_MAX = 1023.0;Wh

// Thermistor-specific values. Replace these with the values from the
// thermistor datasheet used in the circuit.
const float SERIES_RESISTOR = 100000.0;
const float NOMINAL_RESISTANCE = 100000.0;
const float NOMINAL_TEMPERATURE_C = 25.0;
const float BETA_COEFFICIENT = 4540.0;

float readAdc(uint8_t pin) {
  long sum = 0;

  for (int i = 0; i < ADC_SAMPLES; i++) {
    sum += analogRead(pin);
  }

  return sum / (float)ADC_SAMPLES;
}

float readTemperatureC(uint8_t pin) {
  const float adc = readAdc(pin);

  // At 0 or ADC_MAX, the voltage-divider resistance calculation is undefined.
  if (adc <= 0.0 || adc >= ADC_MAX) {
    return NAN;
  }

  const float resistance = SERIES_RESISTOR * adc / (ADC_MAX - adc);

  float steinhart = resistance / NOMINAL_RESISTANCE;
  steinhart = log(steinhart) / BETA_COEFFICIENT;
  steinhart += 1.0 / (NOMINAL_TEMPERATURE_C + 273.15);
  steinhart = 1.0 / steinhart - 273.15;

  return steinhart;
}

void setup() {
  Serial.begin(9600);
}

void loop() {
  static unsigned long lastPrintMs = 0;
  const unsigned long nowMs = millis();

  if (nowMs - lastPrintMs < PRINT_INTERVAL_MS) {
    return;
  }

  lastPrintMs = nowMs;

  Serial.println("A0  | A1  | A2  | A3  | A4  | A5");

  for (uint8_t i = 0; i < CHANNEL_COUNT; i++) {
    const float temperatureC = readTemperatureC(THERMISTOR_PINS[i]);

    if (i > 0) {
      Serial.print(" | ");
    }

    Serial.print(temperatureC, 2);
  }

  Serial.println();
}
