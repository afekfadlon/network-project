/*
 * Lab 0 - Remote LED Control
 * Board 1: toggles its TX line every 1 sec -> controls the LED of Board 2.
 *          Copies its RX line to its own LED (controlled by Board 2).
 * Wiring: TX (pin 5) -> other board's RX (pin 6),
 *         RX (pin 6) <- other board's TX (pin 5), common GND.
 */

#define TX_PIN 5
#define RX_PIN 6
#define LED_PIN 13
#define PERIOD 1000

unsigned long ref_time;
int x = 0;            // current state of the TX line (0/1)

void setup() {
  pinMode(TX_PIN, OUTPUT);
  pinMode(RX_PIN, INPUT);
  pinMode(LED_PIN, OUTPUT);
  ref_time = millis(); // reference time, set at the end of setup
}

void loop() {
  // TX: toggle the line every PERIOD ms
  unsigned long current_time = millis();
  if (current_time - ref_time >= PERIOD) {
    ref_time = current_time;
    x = 1 - x;
    digitalWrite(TX_PIN, x);
  }

  // RX: copy the incoming line state to the LED
  if (digitalRead(RX_PIN) == HIGH) {
    digitalWrite(LED_PIN, HIGH);
  } else {
    digitalWrite(LED_PIN, LOW);
  }
}
