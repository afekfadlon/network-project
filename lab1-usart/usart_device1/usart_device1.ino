// ===== Lab 1 - USART - Device 1 =====
// Synchronous full-duplex link between two boards.
// Each board sends its own clock and data to the other board.

// ---- Settings ----
#define BASE_CHAR 'a'          // sends a-e
#define BIT_TIME  20           // ms, 50Hz clock
#define HALF_BIT_TIME (BIT_TIME / 2)
#define DATA_LEN  8
#define GAP_MIN   500          // random silence after a char
#define GAP_MAX   2000

// ---- Pins ----
#define CLK_OUT 2
#define TX_OUT  3
#define CLK_IN  4
#define RX_IN   5

// ---- TX states ----
#define S_WAIT 0
#define S_HIGH 1
#define S_LOW  2

// ---- TX variables ----
byte tx_state = S_WAIT;
unsigned long tx_last;         // time of last step
unsigned long tx_gap;          // random silence length
byte tx_count = 0;             // place in the 5 chars, 0 to 4
char tx_char;
byte tx_bit = 0;

// ---- RX variables ----
byte rx_last_clk = LOW;        // clock value in previous call
int  rx_frame = 0;             // collects the received bits
byte rx_bit = 0;

void setup() {
  Serial.begin(9600);
  pinMode(CLK_OUT, OUTPUT);
  pinMode(TX_OUT, OUTPUT);
  pinMode(CLK_IN, INPUT);
  pinMode(RX_IN, INPUT);

  digitalWrite(CLK_OUT, LOW);
  randomSeed(analogRead(A0));
  tx_gap = random(GAP_MIN, GAP_MAX);
  tx_last = millis();
}

void loop() {
  usart_tx();
  usart_rx();
}

// Sends one char bit by bit, LSB first.
// Data is put on TX when the clock rises and is not touched when it falls.
// Every call does one step at most and never waits.
void usart_tx() {
  unsigned long now = millis();
  if (now - tx_last < HALF_BIT_TIME) return;

  if (tx_state == S_WAIT) {
    if (now - tx_last < tx_gap) return;          // return without updating tx_last
    tx_char = BASE_CHAR + tx_count;
    tx_count = (tx_count + 1) % 5;
    tx_bit = 0;
    digitalWrite(TX_OUT, bitRead(tx_char, tx_bit));  // send data, LSB first
    digitalWrite(CLK_OUT, HIGH);
    tx_state = S_HIGH;
  }
  else if (tx_state == S_HIGH) {
    digitalWrite(CLK_OUT, LOW);                  // other side samples now, TX is not touched
    tx_state = S_LOW;
  }
  else {                                         // S_LOW
    if (tx_bit < DATA_LEN - 1) {
      tx_bit++;
      digitalWrite(TX_OUT, bitRead(tx_char, tx_bit));  // send data
      digitalWrite(CLK_OUT, HIGH);
      tx_state = S_HIGH;
    } else {
      tx_gap = random(GAP_MIN, GAP_MAX);         // char done
      tx_state = S_WAIT;
    }
  }

  tx_last = now;
}

// Reads one bit from RX on every falling edge of the incoming clock.
// Prints the char after DATA_LEN bits.
void usart_rx() {
  int clk = digitalRead(CLK_IN);

  if (rx_last_clk == HIGH && clk == LOW) {       // falling edge
    rx_frame |= digitalRead(RX_IN) << rx_bit;
    rx_bit++;

    if (rx_bit == DATA_LEN) {
      Serial.println((char)rx_frame);
      rx_frame = 0;
      rx_bit = 0;
    }
  }

  rx_last_clk = clk;
}