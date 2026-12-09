// ===== Lab 2 - UART - Device 1 =====
// Asynchronous full-duplex link between two boards. There is no clock line:
// both boards agree on BIT_TIME in advance, and the receiver syncs itself
// on the START bit of every frame.
//
// Frame (11 bits):  idle(1) | START(0) | D0..D7 (LSB first) | PB (odd) | STOP(1) | idle(1)
//
// Device 1 sends "Afek\n", device 2 sends "Itay\n". Each board prints what it receives.
// No delay / while / busy waiting: uart_tx() and uart_rx() are state machines that
// check the time on every call, do at most one small step and return.

// ---- Settings ----
const char NAME[] = "Afek\n";  // text this board sends, one char per frame
#define BIT_TIME   20000UL     // us, 1/50 sec per bit (same rate as Lab 1)
#define DATA_LEN   8           // data bits in a frame (physical layer)
#define SAMP_NUM   3           // samples that decide a bit (odd)
#define SAMP_DELTA (BIT_TIME / (SAMP_NUM + 2))   // us between samples (4 ms)
#define FRAME_BITS (1 + DATA_LEN + 1 + 1)        // START + DATA + PARITY + STOP
#define FRAME_TIME (FRAME_BITS * BIT_TIME)       // us, 220 ms
#define GAP_MIN    500000L     // us, random silence after a frame (as in Lab 1)
#define GAP_MAX    2000000L
#define GAP_EVERY_CHAR 1       // 1: silence after every char (as in Lab 1), 0: only after the whole name

// ---- Pins ----
#define TX_OUT 3               // to RX_IN of the other board
#define RX_IN  5               // from TX_OUT of the other board

// ---- States (used by both TX and RX) ----
#define S_IDLE   0
#define S_START  1
#define S_DATA   2
#define S_PARITY 3
#define S_STOP   4
#define S_COM_L2 5             // frame done, hand over to layer 2
#define S_ERROR  6             // RX only: bad frame, ignore the line until it ends

// ---- Return values of sample_bit() ----
#define BIT_0      0           // same as the bit value, so it can be used directly
#define BIT_1      1
#define BIT_BAD    2           // the counted samples do not agree
#define BIT_IGNORE 3           // bit time is not over yet, nothing to decide

// ---- TX variables ----
byte tx_state = S_IDLE;
byte tx_busy = 0;              // 1 while a frame is being sent (for layer 2)
unsigned long tx_last;         // start time of the current bit (in IDLE: end of last frame)
unsigned long tx_gap;          // random silence length
byte tx_idx = 0;               // place of the next char in NAME
unsigned int tx_data;          // the char being sent
byte tx_bit;                   // index of the data bit being sent
byte tx_parity;

// ---- RX variables ----
byte rx_state = S_IDLE;
byte rx_busy = 0;              // 1 while a frame is being received (for layer 2)
unsigned long rx_frame_start;  // time the START bit was seen
unsigned long rx_last_samp;    // time of the last sample taken
unsigned int rx_buf;           // samples of the current bit, newest in bit 0
byte rx_samp;                  // samples taken so far in the current bit
unsigned int rx_data;          // collects the received data bits
byte rx_bit;                   // index of the next data bit
byte rx_ones;                  // running XOR of data bits (parity on the fly)
unsigned int mask;             // which samples count, set in setup()

void setup() {
  Serial.begin(9600);
  digitalWrite(TX_OUT, HIGH);  // set HIGH before OUTPUT so the line never drops to 0 (a fake START)
  pinMode(TX_OUT, OUTPUT);
  pinMode(RX_IN, INPUT_PULLUP);  // a disconnected RX reads '1' (idle) instead of floating

  mask = ((1 << SAMP_NUM) - 1) << 1;  // SAMP_NUM = 3 -> 0b1110 (drop first and last sample)

  randomSeed(analogRead(A0));  // A0 is not connected, so the two boards get different sequences
  tx_gap = random(GAP_MIN, GAP_MAX);
  tx_last = micros();
}

void loop() {
  uart_tx();
  uart_rx();
}

// ================= TX =================

// Sends NAME one char per frame. Each state puts its level on the line
// and moves on once that bit has been on the line for BIT_TIME.
void uart_tx() {
  unsigned long now = micros();

  switch (tx_state) {
    case S_IDLE:                                   // line is '1', wait for the random gap
      digitalWrite(TX_OUT, HIGH);
      if (now - tx_last >= tx_gap) {               // time to send
        tx_data   = NAME[tx_idx];
        tx_parity = odd_parity(tx_data);
        tx_bit    = 0;
        tx_busy   = 1;
        tx_last   = now;                           // the START bit begins now
        tx_state  = S_START;
      }
      break;

    case S_START:                                  // START bit is '0'
      digitalWrite(TX_OUT, LOW);
      if (tx_bit_done(now)) tx_state = S_DATA;
      break;

    case S_DATA:                                   // data bits, LSB first
      digitalWrite(TX_OUT, bitRead(tx_data, tx_bit));
      if (tx_bit_done(now)) {
        tx_bit++;
        if (tx_bit == DATA_LEN) tx_state = S_PARITY;
      }
      break;

    case S_PARITY:
      digitalWrite(TX_OUT, tx_parity);
      if (tx_bit_done(now)) tx_state = S_STOP;
      break;

    case S_STOP:                                   // STOP bit is '1'
      digitalWrite(TX_OUT, HIGH);
      if (tx_bit_done(now)) tx_state = S_COM_L2;
      break;

    case S_COM_L2:                                 // frame sent: next char and a new gap
      tx_busy = 0;
      tx_idx++;
      if (NAME[tx_idx] == '\0') tx_idx = 0;        // after '\n' start the name again
      if (GAP_EVERY_CHAR || tx_idx == 0)
        tx_gap = random(GAP_MIN, GAP_MAX);         // gap counts from tx_last = end of the frame
      else
        tx_gap = 0;                                // next char right after the STOP bit
      tx_state = S_IDLE;
      break;

    default:                                       // unknown state: back to a safe idle line
      digitalWrite(TX_OUT, HIGH);
      tx_busy  = 0;
      tx_last  = now;
      tx_state = S_IDLE;
  }
}

// True once the current bit has been on the line for BIT_TIME.
// Moves tx_last to the start of the next bit.
bool tx_bit_done(unsigned long now) {
  if (now - tx_last < BIT_TIME) return false;
  tx_last += BIT_TIME;                             // += (not = now) so small delays do not add up
  return true;
}

// Odd parity: returns the bit that makes the number of 1s in (data + parity) odd.
// This is the only loop in the code (the lab allows a for loop here).
byte odd_parity(unsigned int data) {
  byte p = 1;                                      // XOR of no bits is 0, start from 1 for odd
  for (byte i = 0; i < DATA_LEN; i++) p ^= bitRead(data, i);
  return p;
}

// ================= RX =================

// Waits for the first '0' (START), then reads the frame bit by bit with sample_bit().
// Any bad bit, START != 0, wrong parity or STOP != 1 drops the frame (S_ERROR).
void uart_rx() {
  unsigned long now = micros();
  byte b;

  switch (rx_state) {
    case S_IDLE:
      if (digitalRead(RX_IN) == LOW) {             // first '0': a frame starts now
        rx_frame_start = now;
        rx_last_samp   = now - SAMP_DELTA;          // so the first sample is taken right away
        rx_buf  = 0;
        rx_samp = 0;
        rx_data = 0;
        rx_bit  = 0;
        rx_ones = 0;
        rx_busy = 1;
        rx_state = S_START;
      }
      break;

    case S_START:
      b = sample_bit(now);
      if (b == BIT_IGNORE) break;
      rx_state = (b == BIT_0) ? S_DATA : S_ERROR;  // START must be '0'
      break;

    case S_DATA:
      b = sample_bit(now);
      if (b == BIT_IGNORE) break;
      if (b == BIT_BAD) { rx_state = S_ERROR; break; }
      rx_data |= (unsigned int)b << rx_bit;         // LSB first
      rx_ones ^= b;
      rx_bit++;
      if (rx_bit == DATA_LEN) rx_state = S_PARITY;
      break;

    case S_PARITY:
      b = sample_bit(now);
      if (b == BIT_IGNORE) break;
      if (b == BIT_BAD || (rx_ones ^ b) != 1) {    // data + parity must hold an odd number of 1s
        rx_state = S_ERROR;
        break;
      }
      rx_state = S_STOP;
      break;

    case S_STOP:
      b = sample_bit(now);
      if (b == BIT_IGNORE) break;
      rx_state = (b == BIT_1) ? S_COM_L2 : S_ERROR; // STOP must be '1'
      break;

    case S_COM_L2:                                 // good frame: hand the char to layer 2
      Serial.print((char)rx_data);
      rx_busy  = 0;
      rx_state = S_IDLE;
      break;

    case S_ERROR:
      // Drop the frame and ignore the line for the rest of the frame time, i.e. until
      // FRAME_TIME has passed since the START. How long that is depends on how many bits
      // were read before the error. Going back to IDLE earlier could take a '0' data bit
      // of the broken frame for a new START.
      if (now - rx_frame_start >= FRAME_TIME) {
        rx_busy  = 0;
        rx_state = S_IDLE;
      }
      break;

    default:                                       // unknown state: start over
      rx_busy  = 0;
      rx_state = S_IDLE;
  }
}

// Samples each bit SAMP_NUM+2 times: sample i at i * SAMP_DELTA from the start of the bit.
// Since BIT_TIME = (SAMP_NUM+2) * SAMP_DELTA, the samples of all bits form one even grid:
// one sample every SAMP_DELTA, starting at the START edge.
// Only the SAMP_NUM middle samples count (mask): the first one is on the bit's starting
// edge and the last one is the closest to the next edge.
// Returns BIT_IGNORE until all samples of the bit are taken, then BIT_0, BIT_1 or BIT_BAD.
// The decision comes right after the last sample (SAMP_DELTA before the bit ends). For the
// STOP bit this puts RX back in IDLE before the frame is over, so a START that follows
// right away (or comes a bit early because the other clock is faster) is caught on time.
byte sample_bit(unsigned long now) {
  if (now - rx_last_samp < SAMP_DELTA) return BIT_IGNORE;   // not time for the next sample
  rx_last_samp += SAMP_DELTA;                      // += (not = now) so small delays do not add up
  rx_buf = (rx_buf << 1) | digitalRead(RX_IN);
  rx_samp++;
  if (rx_samp < SAMP_NUM + 2) return BIT_IGNORE;   // bit not fully sampled yet

  unsigned int v = rx_buf & mask;
  rx_buf  = 0;                                     // ready for the next bit
  rx_samp = 0;

  if (v == 0)    return BIT_0;
  if (v == mask) return BIT_1;
  return BIT_BAD;
}
