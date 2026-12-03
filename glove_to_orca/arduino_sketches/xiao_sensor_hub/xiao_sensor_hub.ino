// Glove sensor hub for Seeed XIAO SAMD21.
// 16 rotary sensors through a CD74HC4067 analog mux into one analog pin, plus up to 5 force
// sensors on their own analog pins. Every sweep reads all 16 mux channels (since firmware 1.3);
// which ones are used is decided on the computer, by the calibration. The other settings can be
// changed over USB serial at run time (see COMMANDS), so you only flash this once.
//
// Pins match the perfboard wiring scheme (SparkFun BOB-09056 mux on 3V3, EN to GND).
// Mux channels: C0-C3 thumb (base to tip), C4-C6 index (base, middle, tip), C7-C9 middle,
// C10-C12 ring, C13-C15 little. Rotary sensors: Bourns 3382H (330 deg electrical) on the
// v9b glove; the Alps RDC506018A (333.3 deg) wires the same way.
// Force sensors: FSR from 3V3 to the pin, 10 kOhm pull-down to GND; higher reading = more force.
// Everything runs at 3.3 V. Never put 5 V on a XIAO pin.
//
// OUTPUT, one line per sweep (every sensor read once), 115200 baud, ending in \r\n:
//   $DAT,<seq>,<t_us>,<rot_mask>,<n_frc>,<C0>..<C15>,<frc0>..<frcM>*<XX>
//   $INFO,<board>,<adc_bits>,<rot_mask>,<n_frc>,<avg>,<hz>,<presc>,<samp>,<settle_us>,<streaming>,<fw>*<XX>
//   $OK,<command>*<XX>   $ERR,<message>*<XX>
// <seq> counts sweeps (a gap = lines missed), <t_us> is the XIAO's micros() at the sweep's start.
// <rot_mask> is 4 hex digits, bit n set = mux channel Cn is in the line. It is always FFFF since
// firmware 1.3 (older firmware could read fewer); it stays in the line so older tools still parse it.
// The 16 rotary values follow in channel order, then <n_frc> force values (A1 thumb .. A5 little).
// <XX> is the XOR of every character between '$' and '*', as two hex digits (same as
// rotary_serial.ino). Values are raw 12-bit ADC readings (0..4095), averaged over <avg> reads.
//
// COMMANDS, one per line (end with \n), case does not matter:
//   ?  or  INFO      send the $INFO line
//   CH ALL / ROT 16  accepted and ignored (older scripts send it); all 16 channels are always read.
//                    Any other CH or ROT gets an $ERR: ignore channels in the calibration instead.
//   FRC <0..5>       number of force sensors (FORCE_PINS[0..n-1])
//   AVG <1..64>      ADC reads averaged per value
//   HZ <0..5000>     sweeps per second, 0 = as fast as possible
//   PRESC <3..7>     ADC clock divider: 3=/32 (fastest, 1.5 MHz) .. 7=/512 (slowest)
//   SAMP <0..63>     extra ADC sampling time in half ADC clocks (raise for accuracy)
//   SETTLE <0..1000> microseconds to wait after switching the mux channel
//   START / STOP     start or stop streaming $DAT lines
// Settings are not saved: they reset to the defaults below on power-up.

#include <Arduino.h>
#include "wiring_private.h"  // pinPeripheral()

// ---- PINS ----
const uint8_t MUX_SIG_PIN = A6;                       // mux common output (SIG), on D6/A6
const uint8_t MUX_SEL_PINS[4] = {7, 8, 9, 10};        // S0..S3 (D7..D10); tie mux EN to GND
const uint8_t FORCE_PINS[5] = {A1, A2, A3, A4, A5};   // thumb, index, middle, ring, little

// ---- DEFAULTS ----
const uint8_t MAX_ROT = 16;
const uint8_t MAX_FRC = sizeof(FORCE_PINS) / sizeof(FORCE_PINS[0]);
const char FW_VERSION[] = "1.3";  // 1.2: thumb moved to C0-C3. 1.3: always all 16 mux channels,
                                  // no more 10 ms wait per sweep (was capped at about 80 sweeps/s)
const uint16_t ROT_MASK = 0xFFFF;   // every mux channel, every sweep

struct Settings {
  uint8_t nFrc = 5;
  uint8_t avg = 8;
  uint16_t hz = 200;
  uint8_t presc = 4;      // /64 -> 750 kHz ADC clock
  uint8_t samp = 4;
  uint16_t settleUs = 10;
  bool streaming = true;
} cfg;

uint32_t seq = 0;
uint32_t nextSweepUs = 0;
char line[256];
char cmd[80];
uint8_t cmdLen = 0;

// ---- ADC (direct register access, ~10x faster than analogRead) ----

static inline void adcSync() {
  while (ADC->STATUS.bit.SYNCBUSY) {}
}

static uint8_t adcChannel(uint8_t pin) {
  return g_APinDescription[pin].ulADCChannelNumber;
}

// Applies cfg.presc and cfg.samp. Keeps the factory calibration loaded by the core.
void adcConfigure() {
  ADC->CTRLA.bit.ENABLE = 0;
  adcSync();
  ADC->REFCTRL.reg = ADC_REFCTRL_REFSEL_INTVCC1;  // VDDANA/2, with gain 1/2 -> 0..3.3 V
  ADC->INPUTCTRL.reg = ADC_INPUTCTRL_GAIN_DIV2 | ADC_INPUTCTRL_MUXNEG_GND |
                       ADC_INPUTCTRL_MUXPOS(adcChannel(MUX_SIG_PIN));
  adcSync();
  ADC->CTRLB.reg = ADC_CTRLB_PRESCALER(cfg.presc) | ADC_CTRLB_RESSEL_12BIT;
  adcSync();
  ADC->SAMPCTRL.reg = ADC_SAMPCTRL_SAMPLEN(cfg.samp);
  ADC->AVGCTRL.reg = ADC_AVGCTRL_SAMPLENUM_1 | ADC_AVGCTRL_ADJRES(0);
  adcSync();
  ADC->CTRLA.bit.ENABLE = 1;
  adcSync();
}

static uint16_t adcConvert() {
  ADC->SWTRIG.bit.START = 1;
  while (!ADC->INTFLAG.bit.RESRDY) {}
  return ADC->RESULT.reg;  // reading RESULT clears RESRDY
}

// Selects the pin, throws away one conversion (the input capacitor still holds the
// previous channel's voltage), then averages cfg.avg conversions.
uint16_t readAveraged(uint8_t pin) {
  ADC->INPUTCTRL.bit.MUXPOS = adcChannel(pin);
  adcSync();
  adcConvert();
  uint32_t sum = 0;
  for (uint8_t i = 0; i < cfg.avg; i++) sum += adcConvert();
  return (sum + cfg.avg / 2) / cfg.avg;
}

void muxSelect(uint8_t channel) {
  for (uint8_t b = 0; b < 4; b++) digitalWrite(MUX_SEL_PINS[b], (channel >> b) & 1);
}

// ---- SERIAL OUTPUT ----

// Appends "*XX\r\n" to a "$..." line and writes it.
void sendLine(size_t len) {
  uint8_t sum = 0;
  for (size_t i = 1; i < len; i++) sum ^= (uint8_t)line[i];
  snprintf(line + len, sizeof(line) - len, "*%02X\r\n", sum);
  Serial.write(line, strlen(line));
}

void sendInfo() {
  size_t len = snprintf(line, sizeof(line), "$INFO,xiao_samd21,12,%04X,%u,%u,%u,%u,%u,%u,%u,%s",
                        ROT_MASK, cfg.nFrc, cfg.avg, cfg.hz, cfg.presc, cfg.samp,
                        cfg.settleUs, cfg.streaming ? 1 : 0, FW_VERSION);
  sendLine(len);
}

void sendReply(const char *kind, const char *text) {
  sendLine(snprintf(line, sizeof(line), "$%s,%s", kind, text));
}

void sweep() {
  uint32_t t = micros();
  size_t len = snprintf(line, sizeof(line), "$DAT,%lu,%lu,%04X,%u",
                        (unsigned long)seq++, (unsigned long)t, ROT_MASK, cfg.nFrc);
  for (uint8_t ch = 0; ch < MAX_ROT; ch++) {
    muxSelect(ch);
    if (cfg.settleUs) delayMicroseconds(cfg.settleUs);
    len += snprintf(line + len, sizeof(line) - len, ",%u", readAveraged(MUX_SIG_PIN));
  }
  for (uint8_t f = 0; f < cfg.nFrc; f++) {
    len += snprintf(line + len, sizeof(line) - len, ",%u", readAveraged(FORCE_PINS[f]));
  }
  sendLine(len);
}

// ---- COMMANDS ----

bool parseArg(const char *s, long lo, long hi, long &out) {
  while (*s == ' ') s++;
  char *end;
  long v = strtol(s, &end, 10);
  if (end == s || v < lo || v > hi) return false;
  out = v;
  return true;
}

void handleCommand(char *c) {
  for (char *p = c; *p; p++) *p = toupper(*p);
  long v;
  if (!strcmp(c, "?") || !strcmp(c, "INFO")) { sendInfo(); return; }
  if (!strncmp(c, "CH", 2) || !strncmp(c, "ROT", 3)) {
    // Channel selection was removed in 1.3. Older scripts send "CH ALL" on connect: that's what
    // the XIAO does anyway, so it gets an OK.
    const char *arg = c + (c[0] == 'C' ? 2 : 3);
    while (*arg == ' ') arg++;
    if (!strcmp(arg, "ALL") || !strcmp(arg, "16")) { sendReply("OK", c); sendInfo(); }
    else sendReply("ERR", "all 16 mux channels are always read; ignore channels in the calibration");
    return;
  }
  if (!strcmp(c, "START")) { cfg.streaming = true; nextSweepUs = micros(); }
  else if (!strcmp(c, "STOP")) cfg.streaming = false;
  else if (!strncmp(c, "FRC", 3) && parseArg(c + 3, 0, MAX_FRC, v)) cfg.nFrc = v;
  else if (!strncmp(c, "AVG", 3) && parseArg(c + 3, 1, 64, v)) cfg.avg = v;
  else if (!strncmp(c, "HZ", 2) && parseArg(c + 2, 0, 5000, v)) { cfg.hz = v; nextSweepUs = micros(); }
  else if (!strncmp(c, "PRESC", 5) && parseArg(c + 5, 3, 7, v)) { cfg.presc = v; adcConfigure(); }
  else if (!strncmp(c, "SAMP", 4) && parseArg(c + 4, 0, 63, v)) { cfg.samp = v; adcConfigure(); }
  else if (!strncmp(c, "SETTLE", 6) && parseArg(c + 6, 0, 1000, v)) cfg.settleUs = v;
  else { sendReply("ERR", "bad command or value"); return; }
  sendReply("OK", c);
  sendInfo();
}

void readCommands() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (cmdLen) {
        cmd[cmdLen] = 0;
        handleCommand(cmd);
        cmdLen = 0;
      }
    } else if (cmdLen < sizeof(cmd) - 1) {
      cmd[cmdLen++] = ch;
    }
  }
}

// ---- HOST CONNECTION ----

// True while a program has the port open (DTR set). On the XIAO's core, "if (Serial)" waits 10 ms
// every time it is called, which capped the old loop at about 80 sweeps per second whatever the
// settings. Serial.dtr() reads the same flag without waiting.
bool hostConnected() { return Serial.dtr(); }

// ---- MAIN ----

void setup() {
  Serial.begin(115200);
  for (uint8_t b = 0; b < 4; b++) pinMode(MUX_SEL_PINS[b], OUTPUT);
  pinPeripheral(MUX_SIG_PIN, PIO_ANALOG);
  for (uint8_t f = 0; f < MAX_FRC; f++) pinPeripheral(FORCE_PINS[f], PIO_ANALOG);
  adcConfigure();
  nextSweepUs = micros();
}

void loop() {
  readCommands();
  // Only stream while a program has the port open, so USB writes never stall.
  if (!cfg.streaming || !hostConnected()) return;

  if (cfg.hz) {
    uint32_t period = 1000000UL / cfg.hz;
    int32_t late = (int32_t)(micros() - nextSweepUs);
    if (late < 0) return;
    // If we fell more than one period behind (rate too high), skip ahead instead of bursting.
    nextSweepUs = (late > (int32_t)period) ? micros() + period : nextSweepUs + period;
  }
  sweep();
}
