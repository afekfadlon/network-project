// ======================= Settings =======================
#define CODE_HAMMING 0
#define CODE_CRC     1
#define CODE_TYPE    CODE_CRC

#define NUM_ERRORS   0
#define TX_ENABLED   1

const char NAME[] = "Afek & Itay";

// ======================= Error vector =======================
#define POS(k) (1 << ((k) - 1))

#if CODE_TYPE == CODE_HAMMING
  #if   NUM_ERRORS == 0
    #define ERROR_VEC 0
  #elif NUM_ERRORS == 1
    #define ERROR_VEC (POS(3))
  #elif NUM_ERRORS == 2
    #define ERROR_VEC (POS(5) | POS(6))
  #elif NUM_ERRORS == 3
    #define ERROR_VEC (POS(3) | POS(5) | POS(6))
  #else
    #error "NUM_ERRORS must be 0, 1, 2 or 3"
  #endif
#else
  #if   NUM_ERRORS == 0
    #define ERROR_VEC 0
  #elif NUM_ERRORS == 1
    #define ERROR_VEC 0b000000010000
  #elif NUM_ERRORS == 2
    #define ERROR_VEC 0b000000110000
  #elif NUM_ERRORS == 3
    #define ERROR_VEC 0b000001110000
  #else
    #error "NUM_ERRORS must be 0, 1, 2 or 3"
  #endif
#endif

// ======================= Codes =======================
#define HAM_LEN   7
#define CRC_POLY  0b10011
#define CRC_LEN   4
#define CRC_WORD  (8 + CRC_LEN)

#if CODE_TYPE == CODE_HAMMING
  #define DATA_LEN HAM_LEN
#else
  #define DATA_LEN CRC_WORD
#endif

// ======================= Layer 1 timing =======================
#define BIT_TIME   20000UL
#define SAMP_NUM   3
#define SAMP_DELTA (BIT_TIME / (SAMP_NUM + 2))
#define FRAME_BITS (1 + DATA_LEN + 1 + 1)
#define FRAME_TIME (FRAME_BITS * BIT_TIME)

// ======================= Layer 2 timing =======================
#define GAP_MIN    500000L
#define GAP_MAX    2000000L
#define HALF_GAP   100000UL

#define HALF_TIMEOUT (FRAME_TIME + (HALF_GAP + GAP_MIN) / 2)

// ======================= Serial monitor =======================
#define SERIAL_BAUD 115200

// ======================= Pins =======================
#define TX_OUT 3
#define RX_IN  5

// ======================= Layer 1 states =======================
#define S_IDLE   0
#define S_START  1
#define S_DATA   2
#define S_PARITY 3
#define S_STOP   4
#define S_COM_L2 5
#define S_ERROR  6

// ======================= sample_bit() results =======================
#define BIT_0      0
#define BIT_1      1
#define BIT_BAD    2
#define BIT_IGNORE 3

// ======================= Layer 2 TX states =======================
#define L2_WAIT 0
#define L2_SENT 1

// ======================= Variables =======================

// ---- Flags and buffers between the layers ----
byte layer_2_tx_request = 0;
byte layer_1_tx_busy    = 0;
byte layer_1_rx_busy    = 0;
byte layer_1_rx_ok      = 0;
unsigned int l2_tx_buf;
unsigned int l1_rx_buf;

// ---- Layer 2 TX ----
byte l2tx_state = L2_WAIT;
unsigned long l2tx_last;
unsigned long l2tx_gap;
byte l2tx_idx  = 0;
byte l2tx_half = 0;

// ---- Layer 2 RX ----
byte l2rx_prev_busy = 0;
unsigned long l2rx_last;
byte l2rx_half = 0;
byte l2rx_high;

// ---- Layer 1 TX ----
byte tx_state = S_IDLE;
unsigned long tx_last;
unsigned int tx_data;
byte tx_bit;
byte tx_parity;

// ---- Layer 1 RX ----
byte rx_state = S_IDLE;
unsigned long rx_frame_start;
unsigned long rx_last_samp;
unsigned int rx_buf;
byte rx_samp;
unsigned int rx_data;
byte rx_bit;
byte rx_ones;
unsigned int mask;

// ======================= Function prototypes =======================
void layer2_tx();
void layer2_rx();
unsigned int Hamming47_tx(char c, byte half);
void Hamming47_rx(unsigned int w);
unsigned int CRC4_tx(char c);
void CRC4_rx(unsigned int word);
byte ham_encode(byte nib);
byte ham_syndrome(byte w);
byte ham_data(byte w);
byte crc4_remainder(unsigned int word);
void print_bits(unsigned int v, byte n);
void print_ham(byte w);
void print_crc(unsigned int w);
void uart_tx();
void uart_rx();
bool tx_bit_done(unsigned long now);
byte odd_parity(unsigned int data);
byte sample_bit(unsigned long now);

// ======================= Setup & loop =======================
void setup() {
  Serial.begin(SERIAL_BAUD);
  digitalWrite(TX_OUT, HIGH);
  pinMode(TX_OUT, OUTPUT);
  pinMode(RX_IN, INPUT_PULLUP);

  mask = ((1 << SAMP_NUM) - 1) << 1;

  randomSeed(analogRead(A0));
  l2tx_gap  = random(GAP_MIN, GAP_MAX);
  l2tx_last = micros();

#if CODE_TYPE == CODE_HAMMING
  Serial.print(F("=== Lab 3: Hamming(7,4) | errors per word: "));
  Serial.print(NUM_ERRORS);
  Serial.print(F(" | ERROR_VEC (P1..D4): "));
  print_ham(ERROR_VEC);
#else
  Serial.print(F("=== Lab 3: CRC-4 (x^4+x+1) | errors per word: "));
  Serial.print(NUM_ERRORS);
  Serial.print(F(" | ERROR_VEC: "));
  print_crc(ERROR_VEC);
#endif
  Serial.println(F(" ==="));
}

void loop() {
  layer2_tx();
  layer2_rx();
  uart_tx();
  uart_rx();
}

// ======================= Layer 2 - TX =======================
void layer2_tx() {
  if (!TX_ENABLED) return;
  unsigned long now = micros();

  if (l2tx_state == L2_WAIT) {
    if (now - l2tx_last < l2tx_gap) return;
    if (layer_1_tx_busy) return;
    char c = NAME[l2tx_idx];
#if CODE_TYPE == CODE_HAMMING
    l2_tx_buf = Hamming47_tx(c, l2tx_half);
#else
    l2_tx_buf = CRC4_tx(c);
#endif
    layer_2_tx_request = 1;
    l2tx_state = L2_SENT;
  }
  else {

    if (layer_2_tx_request || layer_1_tx_busy) return;
    l2tx_last = now;
    l2tx_state = L2_WAIT;
#if CODE_TYPE == CODE_HAMMING
    if (l2tx_half == 0) {
      l2tx_half = 1;
      l2tx_gap  = HALF_GAP;
      return;
    }
    l2tx_half = 0;
#endif
    l2tx_idx++;
    if (NAME[l2tx_idx] == '\0') l2tx_idx = 0;
    l2tx_gap = random(GAP_MIN, GAP_MAX);
  }
}

// ---- Hamming TX ----
unsigned int Hamming47_tx(char c, byte half) {
  byte nib  = (half == 0) ? ((byte)c >> 4) : ((byte)c & 0x0F);
  byte word = ham_encode(nib);

  Serial.print(F("[TX] '"));
  Serial.print(c);
  Serial.print(half == 0 ? F("' hi ") : F("' lo "));
  print_bits(nib, 4);
  Serial.print(F(" -> "));
  print_ham(word);

  word ^= ERROR_VEC;
  if (ERROR_VEC != 0) {
    Serial.print(F("  noisy: "));
    print_ham(word);
  }
  Serial.println();
  return word;
}

// ---- CRC TX ----
unsigned int CRC4_tx(char c) {
  unsigned int word = (unsigned int)(byte)c << CRC_LEN;
  word |= crc4_remainder(word);

  Serial.print(F("[TX] '"));
  Serial.print(c);
  Serial.print(F("' -> "));
  print_crc(word);

  word ^= ERROR_VEC;
  if (ERROR_VEC != 0) {
    Serial.print(F("  noisy: "));
    print_crc(word);
  }
  Serial.println();
  return word;
}

// ======================= Layer 2 - RX =======================
void layer2_rx() {
  byte busy = layer_1_rx_busy;
  byte falling = (l2rx_prev_busy == 1 && busy == 0);
  l2rx_prev_busy = busy;
  if (!falling) return;

  if (!layer_1_rx_ok) {
    Serial.println(F("[RX] frame dropped by layer 1"));
    l2rx_half = 0;
    return;
  }
#if CODE_TYPE == CODE_HAMMING
  Hamming47_rx(l1_rx_buf);
#else
  CRC4_rx(l1_rx_buf);
#endif
}

// ---- Hamming RX ----
void Hamming47_rx(unsigned int w) {
  byte word = w;
  unsigned long now = micros();
  if (l2rx_half == 1 && now - l2rx_last > HALF_TIMEOUT) {
    Serial.println(F("[RX] low half lost, new char"));
    l2rx_half = 0;
  }
  l2rx_last = now;

  Serial.print(F("[RX] got "));
  print_ham(word);
  byte syn = ham_syndrome(word);
  if (syn == 0) {
    Serial.print(F(" syn 000 ok"));
  } else {
    Serial.print(F(" syn "));
    print_bits(syn, 3);
    word ^= POS(syn);
    Serial.print(F(" fix pos "));
    Serial.print(syn);
    Serial.print(F(" -> "));
    print_ham(word);
  }
  byte nib = ham_data(word);
  Serial.print(F(" data "));
  print_bits(nib, 4);
  Serial.println();

  if (l2rx_half == 0) {
    l2rx_high = nib;
    l2rx_half = 1;
  } else {
    char c = (l2rx_high << 4) | nib;
    Serial.print(F("[RX] char '"));
    Serial.print(c);
    Serial.print(F("' "));
    print_bits((byte)c, 8);
    Serial.println();
    l2rx_half = 0;
  }
}

// ---- CRC RX ----
void CRC4_rx(unsigned int word) {
  byte rem = crc4_remainder(word);
  char c   = word >> CRC_LEN;

  Serial.print(F("[RX] got "));
  print_crc(word);
  Serial.print(F(" -> '"));
  Serial.print(c);
  if (rem == 0) {
    Serial.println(F("' CRC success"));
  } else {
    Serial.print(F("' CRC fail (remainder "));
    print_bits(rem, CRC_LEN);
    Serial.println(')');
  }
}

// ======================= Calculations (Hamming & CRC) =======================
byte ham_encode(byte nib) {
  byte d1 = bitRead(nib, 3), d2 = bitRead(nib, 2), d3 = bitRead(nib, 1), d4 = bitRead(nib, 0);
  byte p1 = d1 ^ d2 ^ d4;
  byte p2 = d1 ^ d3 ^ d4;
  byte p3 = d2 ^ d3 ^ d4;
  return p1 | (p2 << 1) | (d1 << 2) | (p3 << 3) | (d2 << 4) | (d3 << 5) | (d4 << 6);
}

byte ham_syndrome(byte w) {
  byte s1 = bitRead(w, 0) ^ bitRead(w, 2) ^ bitRead(w, 4) ^ bitRead(w, 6);
  byte s2 = bitRead(w, 1) ^ bitRead(w, 2) ^ bitRead(w, 5) ^ bitRead(w, 6);
  byte s3 = bitRead(w, 3) ^ bitRead(w, 4) ^ bitRead(w, 5) ^ bitRead(w, 6);
  return (s3 << 2) | (s2 << 1) | s1;
}

byte ham_data(byte w) {
  return (bitRead(w, 2) << 3) | (bitRead(w, 4) << 2) | (bitRead(w, 5) << 1) | bitRead(w, 6);
}

byte crc4_remainder(unsigned int word) {
  for (int8_t i = CRC_WORD - 1; i >= CRC_LEN; i--)
    if (bitRead(word, i)) word ^= (unsigned int)CRC_POLY << (i - CRC_LEN);
  return word & 0x0F;
}

// ======================= Printing =======================
void print_bits(unsigned int v, byte n) {
  for (int8_t i = n - 1; i >= 0; i--) Serial.print(bitRead(v, i));
}

void print_ham(byte w) {
  for (byte i = 0; i < HAM_LEN; i++) Serial.print(bitRead(w, i));
}

void print_crc(unsigned int w) {
  print_bits(w >> CRC_LEN, 8);
  Serial.print(' ');
  print_bits(w, CRC_LEN);
}

// ======================= Layer 1 - TX (Lab 2) =======================
void uart_tx() {
  unsigned long now = micros();

  switch (tx_state) {
    case S_IDLE:
      digitalWrite(TX_OUT, HIGH);
      if (layer_2_tx_request) {
        tx_data   = l2_tx_buf;
        tx_parity = odd_parity(tx_data);
        tx_bit    = 0;
        layer_1_tx_busy    = 1;
        layer_2_tx_request = 0;
        tx_last   = now;
        tx_state  = S_START;
      }
      break;

    case S_START:
      digitalWrite(TX_OUT, LOW);
      if (tx_bit_done(now)) tx_state = S_DATA;
      break;

    case S_DATA:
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

    case S_STOP:
      digitalWrite(TX_OUT, HIGH);
      if (tx_bit_done(now)) tx_state = S_COM_L2;
      break;

    case S_COM_L2:
      layer_1_tx_busy = 0;
      tx_state = S_IDLE;
      break;

    default:
      digitalWrite(TX_OUT, HIGH);
      layer_1_tx_busy = 0;
      tx_state = S_IDLE;
  }
}

bool tx_bit_done(unsigned long now) {
  if (now - tx_last < BIT_TIME) return false;
  tx_last += BIT_TIME;
  return true;
}

byte odd_parity(unsigned int data) {
  byte p = 1;
  for (byte i = 0; i < DATA_LEN; i++) p ^= bitRead(data, i);
  return p;
}

// ======================= Layer 1 - RX (Lab 2) =======================
void uart_rx() {
  unsigned long now = micros();
  byte b;

  switch (rx_state) {
    case S_IDLE:
      if (digitalRead(RX_IN) == LOW) {
        rx_frame_start = now;
        rx_last_samp   = now - SAMP_DELTA;
        rx_buf  = 0;
        rx_samp = 0;
        rx_data = 0;
        rx_bit  = 0;
        rx_ones = 0;
        layer_1_rx_ok   = 0;
        layer_1_rx_busy = 1;
        rx_state = S_START;
      }
      break;

    case S_START:
      b = sample_bit(now);
      if (b == BIT_IGNORE) break;
      rx_state = (b == BIT_0) ? S_DATA : S_ERROR;
      break;

    case S_DATA:
      b = sample_bit(now);
      if (b == BIT_IGNORE) break;
      if (b == BIT_BAD) { rx_state = S_ERROR; break; }
      rx_data |= (unsigned int)b << rx_bit;
      rx_ones ^= b;
      rx_bit++;
      if (rx_bit == DATA_LEN) rx_state = S_PARITY;
      break;

    case S_PARITY:
      b = sample_bit(now);
      if (b == BIT_IGNORE) break;
      if (b == BIT_BAD || (rx_ones ^ b) != 1) {
        rx_state = S_ERROR;
        break;
      }
      rx_state = S_STOP;
      break;

    case S_STOP:
      b = sample_bit(now);
      if (b == BIT_IGNORE) break;
      rx_state = (b == BIT_1) ? S_COM_L2 : S_ERROR;
      break;

    case S_COM_L2:
      l1_rx_buf       = rx_data;
      layer_1_rx_ok   = 1;
      layer_1_rx_busy = 0;
      rx_state = S_IDLE;
      break;

    case S_ERROR:

      if (now - rx_frame_start >= FRAME_TIME) {
        layer_1_rx_busy = 0;
        rx_state = S_IDLE;
      }
      break;

    default:
      layer_1_rx_busy = 0;
      rx_state = S_IDLE;
  }
}

byte sample_bit(unsigned long now) {
  if (now - rx_last_samp < SAMP_DELTA) return BIT_IGNORE;
  rx_last_samp += SAMP_DELTA;
  rx_buf = (rx_buf << 1) | digitalRead(RX_IN);
  rx_samp++;
  if (rx_samp < SAMP_NUM + 2) return BIT_IGNORE;

  unsigned int v = rx_buf & mask;
  rx_buf  = 0;
  rx_samp = 0;

  if (v == 0)    return BIT_0;
  if (v == mask) return BIT_1;
  return BIT_BAD;
}
