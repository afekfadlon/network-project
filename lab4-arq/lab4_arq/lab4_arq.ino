// =====================================================================
//  Lab 4 - Data Link Layer & ARQ over Ethernet      (371-1-2413)
//  Afek & Itay
//
//  One sketch for all three parts of the lab. Choose the part and the
//  role (sender / receiver) in the Settings block, then upload the same
//  file to both Arduinos - once with IS_SENDER 1 and once with IS_SENDER 0.
//
//    LAB_PART = PART_FRAME : Part 1 - Ethernet-Wannabe frame + CRC check
//    LAB_PART = PART_SW    : Part 2 - Stop & Wait ARQ  (+ RTT, P, efficiency)
//    LAB_PART = PART_GBN   : Part 3 - Improved S&W / Go-Back-N with window N
//
//  EthernetLab.h (from Moodle) must sit in the same folder as this file.
// =====================================================================
#include "EthernetLab.h"

// ======================= Settings =======================
#define PART_FRAME 1
#define PART_SW    2
#define PART_GBN   3
#define LAB_PART   PART_SW        // <-- choose the part

#define IS_SENDER  1              // 1 = TX (sends data), 0 = RX (sends ACKs)
#define PAIR_NUM   14             // our pair number (group 14)

#define WINDOW_N   3              // GBN window size (start with 3, then push it up)

#define VERBOSE    1              // 1 = print every frame in parts 2/3 (slows the link!)
#define STATS_EVERY 20            // print statistics every this many frames
#define DEBUG_STEPS 0             // 1 = print free RAM + every send step (for debugging resets)
#define CHECK_ACK_CRC 0           // keep 0, as the lab says: EthernetLab.h injects the errors
                                  // inside calculateCRC() on the RX side, so the ACK's FCS is
                                  // itself "wrong" ~10% of the time. Checking it would drop
                                  // good ACKs and double the measured P.

const char NAME[] = "Afek & Itay";   // the actual payload

// ======================= Frame constants =======================
#define ADDR_TX     (0x10 + PAIR_NUM)    // address of the sender Arduino
#define ADDR_RX     (0x00 + PAIR_NUM)    // address of the receiver Arduino
#if IS_SENDER
  #define MY_ADDR   ADDR_TX
  #define PEER_ADDR ADDR_RX
#else
  #define MY_ADDR   ADDR_RX
  #define PEER_ADDR ADDR_TX
#endif

#define FRAME_TYPE  0x00                 // Type field: always 0 (VLAN placeholder)
#define HDR_LEN     4                    // dst + src + type + length
#define FCS_LEN     4                    // CRC32
#define BUF_SIZE    32                   // max frame size we handle (our largest is 21 bytes; small to save RAM)
#define MAX_PAYLOAD (BUF_SIZE - HDR_LEN - FCS_LEN)
#define NAME_LEN    (sizeof(NAME) - 1)   // without the '\0'

// ---- S&W / GBN inner payload: [ACK/DATA][SN][actual payload] ----
#define INNER_HDR   2                    // ACK/DATA byte + SN byte
#define ACK_ID      0                    // ACK/DATA = 0 means ACK, otherwise data length

// ======================= Timing / statistics =======================
#define LINE_RATE        10000000.0      // R = 10 Mbps
#define INIT_TIMEOUT_US  8000000UL       // large timeout until the RTT estimate converges
#define WARMUP_SAMPLES   5               // RTT samples before switching to the RTT-based timeout
#define TIMEOUT_FACTOR   3.0             // timeout = TIMEOUT_FACTOR * average RTT
#define MIN_TIMEOUT_US   2000UL          // never go below this

// ======================= Frame struct (bonus) =======================
// The first 4 members are single bytes, so the first 4 bytes of the struct
// in memory are exactly the 4 header fields. That is why we copy 4 bytes
// with a cast. The payload is a pointer, so it is copied separately.
typedef struct Frame {
  uint8_t  destination_address;
  uint8_t  source_address;
  uint8_t  frame_type;
  uint8_t  length;          // payload length in bytes
  uint8_t* payload;
  uint32_t FCS;
} frame;

// ======================= Buffers =======================
uint8_t tx_buf[BUF_SIZE];       // frame being transmitted
int     tx_len      = 0;
bool    tx_pending  = false;    // sendPackage() has not returned 1 yet
bool    tx_first    = false;    // next sendPackage() call is the first for this frame

uint8_t rx_buf[BUF_SIZE];       // last received frame
uint8_t data_buf[MAX_PAYLOAD];  // inner payload being built

// ======================= Statistics =======================
// sender side
unsigned long attempts    = 0;  // every transmission (incl. retransmissions)
unsigned long successes   = 0;  // X - frames acknowledged
unsigned long retrans     = 0;  // retransmitted frames
unsigned long timeouts    = 0;  // timeout events (one per lost/corrupted frame)
unsigned long rtt_samples = 0;
double        avg_rtt_us  = 0;  // running average RTT [us]
unsigned long timeout_us  = INIT_TIMEOUT_US;
unsigned long t_start     = 0;  // time of the first transmission
bool          started     = false;
unsigned long last_print  = 0;

// receiver side
unsigned long rx_total     = 0; // every frame read
unsigned long rx_bad       = 0; // frames whose CRC failed
unsigned long rx_delivered = 0; // new in-order frames delivered

// ======================= Function prototypes =======================
int  frame_to_array(frame *f, uint8_t *out);
bool array_to_frame(uint8_t *in, frame *f);
void build_and_send(uint8_t *payload, uint8_t len);
bool service_send();
bool receive_frame(frame *f, bool *crc_ok);
void print_frame(frame *f, bool crc_ok);
void print_hex(uint8_t v);
void update_rtt(unsigned long rtt);
void print_sender_stats();
void print_receiver_stats();
void send_data_frame(uint8_t sn);
void send_ack(uint8_t rn);
void part1_tx();
void part1_rx();
void sw_tx();
void gbn_tx();
void arq_rx();

// =====================================================================
//                              Setup & loop
// =====================================================================
// Free RAM between the heap and the stack (AVR). Below ~150 bytes -> resets likely.
int free_ram() {
#ifdef __AVR__
  extern int __heap_start, *__brkval;
  int v;
  return (int)&v - (__brkval == 0 ? (int)&__heap_start : (int)__brkval);
#else
  return -1;
#endif
}

void setup() {
  setAddress(IS_SENDER ? TX : RX, PAIR_NUM);   // also opens Serial at 115200

  Serial.print(F("=== Lab 4 | part "));
  Serial.print(LAB_PART);
  Serial.print(IS_SENDER ? F(" | SENDER") : F(" | RECEIVER"));
  Serial.print(F(" | my addr 0x"));
  print_hex(MY_ADDR);
#if LAB_PART == PART_GBN
  Serial.print(F(" | N = "));
  Serial.print(WINDOW_N);
#endif
  Serial.println(F(" ==="));
#if DEBUG_STEPS
  Serial.print(F("[DBG] free RAM = "));
  Serial.println(free_ram());
#endif
}

void loop() {
#if   LAB_PART == PART_FRAME
  #if IS_SENDER
    part1_tx();
  #else
    part1_rx();
  #endif
#elif LAB_PART == PART_SW
  #if IS_SENDER
    sw_tx();
  #else
    arq_rx();
  #endif
#elif LAB_PART == PART_GBN
  #if IS_SENDER
    gbn_tx();
  #else
    arq_rx();                 // GBN receiver = S&W receiver (receive window of 1)
  #endif
#else
  #error "LAB_PART must be PART_FRAME, PART_SW or PART_GBN"
#endif
}

// =====================================================================
//                   Ethernet-Wannabe frame (Part 1)
// =====================================================================

// Serialize a frame into an array: [dst|src|type|len|payload|CRC32].
// Computes the CRC over everything before it and stores it in f->FCS.
int frame_to_array(frame *f, uint8_t *out) {
  for (int i = 0; i < HDR_LEN; i++)                 // header: first 4 bytes of the struct
    out[i] = *((uint8_t *)f + i);
  for (int i = 0; i < f->length; i++)               // payload
    out[HDR_LEN + i] = f->payload[i];

  f->FCS = calculateCRC(out, HDR_LEN + f->length);  // CRC over header + payload
  *((uint32_t *)(out + HDR_LEN + f->length)) = f->FCS;
  return HDR_LEN + f->length + FCS_LEN;
}

// Parse an array into a frame and verify the CRC. Returns true if the CRC is OK.
// f->payload points into the input array (no copy).
bool array_to_frame(uint8_t *in, frame *f) {
  f->destination_address = in[0];
  f->source_address      = in[1];
  f->frame_type          = in[2];
  f->length              = in[3];
  f->payload             = in + HDR_LEN;

  if (f->length > MAX_PAYLOAD) {      // corrupted length - would read past the buffer
    f->FCS = 0;
    return false;
  }
  f->FCS = *((uint32_t *)(in + HDR_LEN + f->length));
  return calculateCRC(in, HDR_LEN + f->length) == f->FCS;
}

// Build a frame around `payload` and start transmitting it.
void build_and_send(uint8_t *payload, uint8_t len) {
  frame f;
  f.destination_address = PEER_ADDR;
  f.source_address      = MY_ADDR;
  f.frame_type          = FRAME_TYPE;
  f.length              = len;
  f.payload             = payload;

  memset(tx_buf, 0, BUF_SIZE);
  tx_len     = frame_to_array(&f, tx_buf);
  tx_pending = true;
  tx_first   = true;
}

// Non-blocking transmit: call every loop(). sendPackage() returns 1 when the
// transmission is complete, 0 while the line is busy - so we keep calling it.
// Returns true only in the iteration where the FIRST call was made: this is
// the moment the timers start (per the lab: "start your timer after the
// first call to sendPackage()").
bool service_send() {
  if (!tx_pending) return false;
  bool first = tx_first;
  tx_first = false;
#if DEBUG_STEPS
  if (first) { Serial.print(F("[DBG] start send, len ")); Serial.print(tx_len);
               Serial.print(F(", free RAM ")); Serial.println(free_ram()); }
#endif
  if (sendPackage(tx_buf, tx_len)) {
    tx_pending = false;
#if DEBUG_STEPS
    Serial.println(F("[DBG] packet sent"));
#endif
  }
  return first;
}

// Read one frame if available. Returns false if nothing new arrived.
bool receive_frame(frame *f, bool *crc_ok) {
  memset(rx_buf, 0, BUF_SIZE);
  if (!readPackage(rx_buf, BUF_SIZE)) return false;
  *crc_ok = array_to_frame(rx_buf, f);
  return true;
}

void print_hex(uint8_t v) {
  if (v < 0x10) Serial.print('0');
  Serial.print(v, HEX);
}

void print_frame(frame *f, bool crc_ok) {
  Serial.print(F("dst 0x"));   print_hex(f->destination_address);
  Serial.print(F(" | src 0x")); print_hex(f->source_address);
  Serial.print(F(" | type "));  Serial.print(f->frame_type);
  Serial.print(F(" | len "));   Serial.print(f->length);
  Serial.print(F(" | payload \""));
  if (f->length <= MAX_PAYLOAD)
    for (int i = 0; i < f->length; i++) Serial.print((char)f->payload[i]);
  Serial.print(F("\" | FCS 0x"));
  Serial.print((unsigned long)f->FCS, HEX);
  Serial.println(crc_ok ? F(" | CRC OK") : F(" | CRC FAIL"));
}

// ---------------- Part 1 - TX ----------------
// Build a frame with the names, send it; when sending is complete, build
// a new one and send again.
void part1_tx() {
  if (!tx_pending) {
    for (uint8_t i = 0; i < NAME_LEN; i++) data_buf[i] = NAME[i];
    build_and_send(data_buf, NAME_LEN);
    attempts++;
    Serial.print(F("[TX] frame #"));
    Serial.print(attempts);
    Serial.print(F(" sent, size "));
    Serial.println(tx_len);
  }
  service_send();
}

// ---------------- Part 1 - RX ----------------
// Receive, print every field, verify the CRC.
void part1_rx() {
  frame f;
  bool ok;
  if (!receive_frame(&f, &ok)) return;
  rx_total++;
  if (!ok) rx_bad++;

  Serial.print(F("[RX] #"));
  Serial.print(rx_total);
  Serial.print(F(" "));
  print_frame(&f, ok);
  if (rx_total % STATS_EVERY == 0) print_receiver_stats();
}

// =====================================================================
//                    Shared ARQ helpers (Parts 2 & 3)
// =====================================================================

// Data frame: inner payload = [len(NAME)][SN][NAME]
void send_data_frame(uint8_t sn) {
  data_buf[0] = NAME_LEN;               // ACK/DATA != 0  -> data, value = data length
  data_buf[1] = sn;
  for (uint8_t i = 0; i < NAME_LEN; i++) data_buf[INNER_HDR + i] = NAME[i];
  build_and_send(data_buf, INNER_HDR + NAME_LEN);
}

// ACK frame: inner payload = [0][RN], no actual payload. RN = next expected SN.
void send_ack(uint8_t rn) {
  data_buf[0] = ACK_ID;
  data_buf[1] = rn;
  build_and_send(data_buf, INNER_HDR);
}

// Running average: RTT_n = (n-1)/n * RTT_(n-1) + 1/n * rtt
void update_rtt(unsigned long rtt) {
  rtt_samples++;
  double n = (double)rtt_samples;
  avg_rtt_us = (n - 1.0) / n * avg_rtt_us + (double)rtt / n;

  if (rtt_samples >= WARMUP_SAMPLES) {          // estimate has converged
    unsigned long t = (unsigned long)(TIMEOUT_FACTOR * avg_rtt_us);
    timeout_us = (t < MIN_TIMEOUT_US) ? MIN_TIMEOUT_US : t;
  }
}

// RTT, error probability, measured efficiency and the theoretical one.
void print_sender_stats() {
  double T      = (micros() - t_start) / 1e6;                 // [s]
  double D      = NAME_LEN * 8.0;                             // useful bits per frame
  double L      = (HDR_LEN + INNER_HDR + NAME_LEN + FCS_LEN) * 8.0;  // frame bits
  double U      = (successes * D) / T / LINE_RATE;            // measured efficiency
  // Sender's estimate of P: every corrupted frame causes exactly one timeout,
  // so P ~ timeouts / (good frames + timeouts). (In GBN, retrans/attempts would
  // over-count: one error triggers up to N retransmissions.)
  double P      = (successes + timeouts) ? (double)timeouts / (successes + timeouts) : 0;
  double t_tr   = L / LINE_RATE;                              // t_trans [s]
  double a      = (avg_rtt_us / 1e6) / (2.0 * t_tr);          // a = t_prop / t_trans, RTT ~ 2 t_prop

#if LAB_PART == PART_SW
  double S = (1.0 - P) / (1.0 + 2.0 * a);                     // S&W
#else
  double S;
  double N = WINDOW_N;
  if (N >= 1.0 + 2.0 * a) S = (1.0 - P) / (1.0 + 2.0 * a * P);
  else                    S = N * (1.0 - P) / ((1.0 + 2.0 * a) * (1.0 - P + N * P));
#endif

  Serial.print(F("[STATS] X=")); Serial.print(successes);
  Serial.print(F(" tx=")); Serial.print(attempts);
  Serial.print(F(" retx=")); Serial.print(retrans);
  Serial.print(F(" timeouts=")); Serial.print(timeouts);
  Serial.print(F(" | RTT=")); Serial.print(avg_rtt_us, 1);
  Serial.print(F("us timeout=")); Serial.print(timeout_us);
  Serial.print(F("us | P=")); Serial.print(P, 4);
  Serial.print(F(" | U_meas=")); Serial.print(U, 6);
  Serial.print(F(" | a=")); Serial.print(a, 1);
  Serial.print(F(" S_theory=")); Serial.print(S, 6);
  Serial.print(F(" S_theory*D/L=")); Serial.println(S * D / L, 6);
}

void print_receiver_stats() {
  Serial.print(F("[STATS] total=")); Serial.print(rx_total);
  Serial.print(F(" bad=")); Serial.print(rx_bad);
  Serial.print(F(" delivered=")); Serial.print(rx_delivered);
  Serial.print(F(" | P_error=")); Serial.println(rx_total ? (double)rx_bad / rx_total : 0, 4);
}

// =====================================================================
//              ARQ receiver - used by both S&W and GBN
// =====================================================================
// Receive window of 1: accept only the frame whose SN == RN, then RN++.
// After every good data frame (new or duplicate) answer with ACK(RN).
// Frames with a bad CRC are counted and dropped - no ACK, the sender's
// timeout handles them.
uint8_t rn       = 0;       // next expected sequence number
bool    ack_due  = false;   // an ACK is waiting for the line to become free

void arq_rx() {
  frame f;
  bool ok;

  if (receive_frame(&f, &ok)) {
    rx_total++;
    if (!ok) {
      rx_bad++;
      if (VERBOSE) Serial.println(F("[RX] CRC FAIL - dropped"));
    }
    else if (f.destination_address == MY_ADDR &&
             f.length >= INNER_HDR && f.payload[0] != ACK_ID) {
      uint8_t sn = f.payload[1];
      if (sn == rn) {                                   // the expected frame
        rx_delivered++;
        if (VERBOSE) {
          Serial.print(F("[RX] SN ")); Serial.print(sn);
          Serial.print(F(" \""));
          for (int i = INNER_HDR; i < f.length; i++) Serial.print((char)f.payload[i]);
          Serial.println('"');
        }
        rn++;                                           // wraps 255 -> 0
      } else if (VERBOSE) {
        Serial.print(F("[RX] SN ")); Serial.print(sn);
        Serial.print(F(" out of order (expect ")); Serial.print(rn);
        Serial.println(F(") - discarded"));
      }
      ack_due = true;                                   // ACK for new and duplicate frames
    }
    if (rx_total % STATS_EVERY == 0) print_receiver_stats();
  }

  // ACKs are cumulative, so if the line is busy we just send the latest RN later.
  if (ack_due && !tx_pending) {
    send_ack(rn);
    ack_due = false;
  }
  service_send();
}

// =====================================================================
//                       Part 2 - Stop & Wait sender
// =====================================================================
uint8_t       sw_sn          = 0;      // SN of the current frame
bool          sw_waiting     = false;  // frame sent, waiting for its ACK
bool          sw_resent      = false;  // current frame was retransmitted (Karn)
unsigned long sw_t_sent      = 0;      // time of the last (re)transmission

void sw_tx() {
  frame f;
  bool ok;
  unsigned long now;

  // 1. ACK?
  if (receive_frame(&f, &ok) && (ok || !CHECK_ACK_CRC)) {
    if (f.destination_address == MY_ADDR && f.length >= INNER_HDR &&
        f.payload[0] == ACK_ID && sw_waiting &&
        f.payload[1] == (uint8_t)(sw_sn + 1)) {          // RN = next expected = SN+1
      now = micros();
      if (!sw_resent) update_rtt(now - sw_t_sent);       // only unambiguous samples
      successes++;
      sw_sn++;
      sw_waiting = false;
      if (VERBOSE) { Serial.print(F("[TX] ACK, RN ")); Serial.println(f.payload[1]); }
      if (successes - last_print >= STATS_EVERY) { last_print = successes; print_sender_stats(); }
    }
    // Resync: an ACK that is neither SN+1 nor SN means one of the boards was
    // reset (e.g. power glitch). Jump to the SN the receiver expects.
    else if (f.destination_address == MY_ADDR && f.length >= INNER_HDR &&
             f.payload[0] == ACK_ID && f.payload[1] != sw_sn) {
      Serial.print(F("[TX] resync: receiver expects SN ")); Serial.println(f.payload[1]);
      sw_sn      = f.payload[1];
      sw_waiting = false;
      sw_resent  = true;               // no RTT sample for this one
    }
  }

  // 2. Timeout -> retransmit the same frame
  if (sw_waiting && !tx_pending && (micros() - sw_t_sent > timeout_us)) {
    retrans++;
    timeouts++;
    sw_resent = true;
    if (VERBOSE) { Serial.print(F("[TX] timeout, resend SN ")); Serial.println(sw_sn); }
    send_data_frame(sw_sn);
  }

  // 3. Idle -> send the next frame
  if (!sw_waiting && !tx_pending) {
    sw_resent = false;
    send_data_frame(sw_sn);
  }

  // 4. Drive the transmission; start the timer after the first sendPackage()
  if (service_send()) {
    sw_t_sent  = micros();
    sw_waiting = true;
    attempts++;
    if (!started) { started = true; t_start = sw_t_sent; }
  }
}

// =====================================================================
//              Part 3 - Improved S&W (Go-Back-N) sender
// =====================================================================
// Sequence numbers are kept as 32-bit counters inside the sender (never
// wrap in practice); only the low byte goes on the wire as SN. This keeps
// the window arithmetic simple and lets us index per-frame data by seq % N.
unsigned long gbn_base     = 0;            // oldest unacknowledged frame
unsigned long gbn_next     = 0;            // next frame to transmit
unsigned long gbn_max_sent = 0;            // first frame never sent yet
unsigned long gbn_sending  = 0;            // seq of the frame in tx_buf
unsigned long gbn_timer    = 0;            // start time of the timer for gbn_base
unsigned long send_time[WINDOW_N];         // last transmission time of each frame in the window
bool          resent[WINDOW_N];            // was it retransmitted? (Karn - skip RTT sample)

void gbn_tx() {
  frame f;
  bool ok;
  unsigned long now;

  // 1. ACK - cumulative: RN means "all frames before RN arrived"
  if (receive_frame(&f, &ok) && (ok || !CHECK_ACK_CRC)) {
    if (f.destination_address == MY_ADDR && f.length >= INNER_HDR &&
        f.payload[0] == ACK_ID) {
      uint8_t k = (uint8_t)(f.payload[1] - (uint8_t)gbn_base);  // how many frames it acks
      if (k >= 1 && k <= gbn_next - gbn_base) {
        now = micros();
        unsigned long last = gbn_base + k - 1;                  // frame that triggered this ACK
        if (!resent[last % WINDOW_N]) update_rtt(now - send_time[last % WINDOW_N]);
        successes += k;
        gbn_base  += k;                                         // slide the window
        gbn_timer  = now;                                       // restart timer for new base
        if (VERBOSE) { Serial.print(F("[TX] ACK, RN ")); Serial.println(f.payload[1]); }
        if (successes - last_print >= STATS_EVERY) { last_print = successes; print_sender_stats(); }
      }
      // Resync: RN outside the window (and not a duplicate of base) -> a board
      // was reset. Restart the window at the receiver's RN, without counting it.
      else if (k != 0 && !tx_pending) {
        Serial.print(F("[TX] resync: receiver expects SN ")); Serial.println(f.payload[1]);
        gbn_base += k;
        gbn_next = gbn_max_sent = gbn_base;
      }
    }
  }

  // 2. Timeout on the oldest frame -> go back N: resend everything from base
  if (gbn_base != gbn_next && !tx_pending && (micros() - gbn_timer > timeout_us)) {
    for (unsigned long s = gbn_base; s < gbn_next; s++) resent[s % WINDOW_N] = true;
    retrans  += gbn_next - gbn_base;
    timeouts++;
    if (VERBOSE) { Serial.print(F("[TX] timeout, go back to SN ")); Serial.println((uint8_t)gbn_base); }
    gbn_next  = gbn_base;
  }

  // 3. Window not full -> send the next frame
  if (!tx_pending && gbn_next < gbn_base + WINDOW_N) {
    gbn_sending = gbn_next;
    send_data_frame((uint8_t)gbn_sending);
  }

  // 4. Drive the transmission; record times at the first sendPackage()
  if (service_send()) {
    now = micros();
    if (gbn_sending >= gbn_max_sent) {                  // first time this frame is sent
      resent[gbn_sending % WINDOW_N] = false;
      gbn_max_sent = gbn_sending + 1;
    }
    send_time[gbn_sending % WINDOW_N] = now;
    if (gbn_sending == gbn_base) gbn_timer = now;       // timer runs for the oldest frame
    gbn_next = gbn_sending + 1;
    attempts++;
    if (!started) { started = true; t_start = now; }
  }
}