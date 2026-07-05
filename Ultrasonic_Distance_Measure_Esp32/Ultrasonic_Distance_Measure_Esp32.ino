/*
  ESP32 Ultrasonic Sensor (HC-SR04) Test Sketch
  - Reads distance from an HC-SR04 sensor.
  - Prints the distance in centimeters (cm) to the Serial Monitor.
  - Delay of 500ms between readings.
*/

// Define the pins for the ultrasonic sensor
const int TRIG_PIN = 26;
const int ECHO_PIN = 27;

void setup() {
  // Start the Serial Monitor at a 115200 baud rate
  Serial.begin(115200);
  delay(100); // Give serial a moment to initialize

  // Set the pin modes
  pinMode(TRIG_PIN, OUTPUT); // Trig pin will send a pulse
  pinMode(ECHO_PIN, INPUT);  // Echo pin will listen for the return pulse

  Serial.println("=== Ultrasonic Sensor Test ===");
  Serial.println("Measuring distance...");
}

void loop() {
  // --- 1. Trigger the sensor ---
  // Ensure the trigger pin is low first
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  long duration_us = pulseIn(ECHO_PIN, HIGH, 30000);
  float distance_cm = duration_us * 0.0343 / 2.0;

  // --- 4. Print the result ---
  Serial.print("Distance: ");

  if (duration_us == 0) {
    // If pulseIn() timed out, the duration will be 0.
    Serial.println("Failed to read from sensor (out of range or bad wiring).");
  } else {
    Serial.print(distance_cm);
    Serial.println(" cm");
  }

  // Wait for 500 milliseconds before the next reading
  delay(500);
}