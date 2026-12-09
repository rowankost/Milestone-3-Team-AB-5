/**
 * Measure range to target with ultrasonic sensor
 * @return Range to target in centimeters
 */
int rangeToTarget() {
  const int TRIG = 41;  // Pin connected to the ultrasonic sensor TRIG
  const int ECHO = 39;  // Pin connected to the ultrasonic sensor ECHO

  pinMode(TRIG, OUTPUT);
  pinMode(ECHO, INPUT);

  // Send trigger pulse
  digitalWrite(TRIG, HIGH);
  delayMicroseconds(15);
  digitalWrite(TRIG, LOW);

  // Measure echo pulse
  long dt = pulseIn(ECHO, HIGH);

  return dt / 58;  // Estimate range to target
}






















// Get range to target with ultrasonic sensor and print to serial monitor
// void testRangeSensor() {
//   while (true) {
//     int range = rangeToTarget();
//     Serial.print("Range to target: ");
//     Serial.print(range);
//     Serial.println(" cm");
//     delay(1000);
//   }
// }
