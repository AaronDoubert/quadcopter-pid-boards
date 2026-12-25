// PID_Board_Mini firmware. The PID is analog; see lib/flight/flight.h for what this chip does.
// tick() is the control loop. It runs in the IMU's data-ready interrupt, 1660 times a second.
// loop() only does the USB console, the LED, and a slow stand-in tick if the IMU goes quiet.
#include <Arduino.h>
#include "hw.h"

extern "C" bool CDC_connected();              // true while a program on the PC has the port open

static Flight flight;
static Inputs in; static Outputs out;
static Uart radio(PB7, PB6);
static volatile uint32_t last_tick_us = 0, ticks = 0, tick_len_us = 0;
static bool ready = false;

static void run(bool imu_ok) {
  static uint32_t last = micros(); static uint32_t dac_good_ms = 0;
  uint32_t now = micros();
  in.dt = constrain((now - last) * 1e-6f, 0.2e-3f, 2e-3f); last = now;
  in.ms = millis();
  while (radio.available()) flight.rx.byte(radio.read(), in.ms);
  hw::adc_read(in.u);
  in.imu_ok = imu_ok; in.vg = hw::vg; in.vbat = hw::vbat;
  in.dac_ok = in.ms - dac_good_ms < 20 && hw::dac_found == 3;
  flight.step(in, out);
  hw::esc_write(out.esc_us);
  hw::integrators(out.integrators_run);
  if (hw::dacs_send(out.dac, hw::vg)) dac_good_ms = in.ms;
  hw::watchdog_kick();
  ticks++; tick_len_us = micros() - now;
}

static void tick() {
  if (!ready) return;
  bool ok = hw::imu_read(in.gyro, in.acc);
  last_tick_us = micros();
  run(ok);
}

// ---------------------------------------------------------------- console
// Never wait on USB for long: print only what fits, drop the rest
struct Out : Print {
  size_t write(uint8_t c) override { return write(&c, 1); }
  size_t write(const uint8_t *p, size_t n) override {
    uint32_t t = millis(); size_t sent = 0;
    while (sent < n) {
      size_t k = min((size_t)max(SerialUSB.availableForWrite(), 0), n - sent);
      if (k) sent += SerialUSB.write(p + sent, k);
      if (!CDC_connected() || millis() - t > 50) break;
    }
    return sent;
  }
} con;

static const char *const WHY[] = {"no radio", "arm switch must go off first", "throttle not at zero", "not level", "waiting for stillness (gyro zero)",
  "motion sensor not answering", "a DAC is not answering", "PID outputs not at VG (trimpots fitted?)", "no battery", "battery low", "USB open (type: usbarm)", "bench test running"};
static void why(uint16_t b) { bool any = false; for (int i = 0; i < 12; i++) if (b >> i & 1) { con.print(any ? ", " : ""); con.print(WHY[i]); any = true; } if (!any) con.print("nothing"); }
static void num(const char *name, float v, int digits, const char *unit = "") { con.print(name); con.print(v, digits); con.print(unit); }

static void show_status() {
  con.print(flight.armed ? "ARMED\r\n" : "Disarmed. Stopping it from arming: ");
  if (!flight.armed) { why(flight.blocks & ~SWITCH_ON ? flight.blocks & ~SWITCH_ON : flight.blocks); con.println(); }
  if (flight.last_disarm) { con.print("Last disarm caused by: "); why(flight.last_disarm); con.println(); }
  num("VG ", hw::vg, 3, " V (2.3 to 2.6)   "); num("battery ", hw::vbat, 2, " V   "); num("ESC current pin ", hw::current_v, 3, " V\r\n");
  num("PID outputs at rest: roll ", flight.u_zero[0] * 1000, 0, " mV, "); num("pitch ", flight.u_zero[1] * 1000, 0, " mV, "); num("yaw ", flight.u_zero[2] * 1000, 0, " mV\r\n");
  con.print("Motion sensor: "); con.println(in.imu_ok ? "ok" : "NOT OK");
  con.print("DAC U3: "); con.print(hw::dac_found & 1 ? "ok" : "NOT FOUND"); con.print("   DAC U4: "); con.print(hw::dac_found & 2 ? "ok" : "NOT FOUND");
  con.print("   write errors: "); con.println(hw::dac_errors);
  static uint32_t t0, k0; uint32_t t1 = millis(), k1 = ticks;
  num("Control loop: ", (k1 - k0) * 1000.0f / (t1 - t0 + 1), 0, " per second, "); con.print(tick_len_us); con.println(" us each"); t0 = t1; k0 = k1;
  con.print("Radio frames: "); con.print(flight.rx.frames); con.print("   bad bytes: "); con.println(flight.rx.errors);
}
static void show_imu() {
  num("roll ", flight.att.roll_deg(), 1); num("  pitch ", flight.att.pitch_deg(), 1);
  num("   deg/s: roll ", flight.rate[0], 1); num(" pitch ", flight.rate[1], 1); num(" yaw ", flight.rate[2], 1);
  num("   g: ", in.acc[0], 2); num(" ", in.acc[1], 2); num(" ", in.acc[2], 2, "\r\n");
}
static void show_rx() {
  for (int i = 0; i < 8; i++) { con.print("ch"); con.print(i + 1); con.print(' '); con.print(flight.rx.ch[i]); con.print("  "); }
  num("| roll ", flight.cmd[0], 1); num(" nose-down ", flight.cmd[1], 1); num(" yaw ", flight.cmd[2], 1); num(" throttle ", flight.throttle * 100, 0, "%\r\n");
}
static void show_pots() {
  // name, gain letter, target ohms from sim/gains/first_flight_gains.md
  static const struct { const char *ref; uint8_t axis; char pot; float target; } P[] = {
    {"RV201 roll  KP", 0, 'P', 20e3}, {"RV202 roll  KI", 0, 'I', 80e3}, {"RV203 roll  KD", 0, 'D', 90e3}, {"RV204 roll  GO", 0, 'G', 23.8e3},
    {"RV301 pitch KP", 1, 'P', 20e3}, {"RV302 pitch KI", 1, 'I', 80e3}, {"RV303 pitch KD", 1, 'D', 90e3}, {"RV304 pitch GO", 1, 'G', 22.5e3},
    {"RV401 yaw   KP", 2, 'P', 70e3}, {"RV402 yaw   KI", 2, 'I', 20e3}};
  const PotMeter &m = flight.pots;
  for (int a = 0; a < 3; a++) if (!m.ok[a]) { con.print(a == 0 ? "roll" : a == 1 ? "pitch" : "yaw"); con.println(": PROBLEM, readings make no sense. Trimpots not fitted, or a wrong connection. Do not fly."); }
  for (auto &p : P) {
    if (!m.ok[p.axis]) continue;
    float g = p.pot == 'P' ? m.kp[p.axis] : p.pot == 'I' ? m.ki[p.axis] : p.pot == 'D' ? m.kd[p.axis] : m.go_cmd[p.axis];
    float r = PotMeter::ohms(p.axis, p.pot, g), e = r - p.target;
    con.print(p.ref); num("  about ", r / 1000, 1, "k"); num("   first-flight target ", p.target / 1000, 1, "k   ");
    if (fabsf(e) < (p.pot == 'G' ? 1.5e3f : 3e3f)) con.println("good");
    else { num(e < 0 ? "turn clockwise about " : "turn counterclockwise about ", fabsf(e) / (p.pot == 'G' ? 50e3f : 100e3f) * 12, 1, " turns\r\n"); }
  }
}

static const char HELP[] =
  "status        what works, and what stops it from arming\r\n"
  "imu | rx      motion sensor | radio channels\r\n"
  "pots          measure the trimpots and say which way to turn them\r\n"
  "live imu|rx|pots   repeat until you press Enter\r\n"
  "dac N V       put V volts (from VG) on DAC channel N, 0-7; \"dac off\" ends it\r\n"
  "level         on a flat surface: prints the trim for config.h\r\n"
  "propsoff      then: motor N US   spin motor N for 2 s, US = 1000 to 1200\r\n"
  "usbarm        allow arming while this window is open\r\n"
  "reboot | dfu  restart | restart into the USB loader for new firmware\r\n";

static int live = 0; static bool props_off = false;
static bool begin_pots() { bool ok; noInterrupts(); ok = !flight.armed; if (ok) { flight.pots.start(); flight.bench = Flight::POTS; } interrupts(); return ok; }

__attribute__((noinline)) static void command(char *s) {
  char *arg = strchr(s, ' '); if (arg) *arg++ = 0; else arg = s + strlen(s);
  live = 0;
  if (!*s) return;
  if (!strcmp(s, "status")) show_status();
  else if (!strcmp(s, "imu")) show_imu();
  else if (!strcmp(s, "rx")) show_rx();
  else if (!strcmp(s, "live")) live = !strcmp(arg, "rx") ? 2 : !strcmp(arg, "pots") ? 3 : 1;
  else if (flight.armed) con.println("Disarm first.");
  else if (!strcmp(s, "pots")) { live = 4; begin_pots(); }
  else if (!strcmp(s, "dac")) {
    char *v = strchr(arg, ' '); int n = atoi(arg);
    if (v && n >= 0 && n < D_COUNT) { noInterrupts(); flight.test_dac[n] = constrain((float)atof(v), -2.4f, 2.4f); flight.bench = Flight::SETDAC; interrupts(); con.println("ok"); }
    else { noInterrupts(); memset(flight.test_dac, 0, sizeof flight.test_dac); if (flight.bench == Flight::SETDAC) flight.bench = Flight::IDLE; interrupts(); con.println("DACs back to normal"); }
  }
  else if (!strcmp(s, "level")) { num("LEVEL_TRIM_ROLL_DEG = ", flight.att.roll_deg(), 2); num("   LEVEL_TRIM_PITCH_DEG = ", flight.att.pitch_deg(), 2, "\r\n"); }
  else if (!strcmp(s, "propsoff")) { props_off = true; con.println("Motor test unlocked until restart."); }
  else if (!strcmp(s, "motor")) {
    char *v = strchr(arg, ' '); int n = atoi(arg), us = v ? atoi(v) : 0;
    if (!props_off) con.println("Take the propellers off, then type: propsoff");
    else if (n < 1 || n > 4 || us < 1000 || us > (int)MOTOR_TEST_MAX_US) con.println("motor 1-4, 1000-1200");
    else { noInterrupts(); flight.test_motor = n - 1; flight.test_us = us; flight.test_until = millis() + 2000; flight.bench = Flight::MOTOR; interrupts(); con.println("ok"); }
  }
  else if (!strcmp(s, "usbarm")) { flight.allow_usb = true; con.println("Arming allowed with USB open, until restart. Propellers off."); }
  else if (!strcmp(s, "reboot") || !strcmp(s, "dfu")) { con.println("bye"); delay(100); hw::reboot(*s == 'd'); }
  else con.print(HELP);
}

void setup() {
  hw::boot();
  SerialUSB.begin();
  radio.begin(420000);
  hw::adc_begin();
  hw::dacs_begin();
  pinMode(PB2, INPUT);
  attachInterrupt(digitalPinToInterrupt(PB2), tick, RISING);
  hw::imu_begin();
  hw::watchdog_start();
  last_tick_us = micros();
  ready = true;
}

void loop() {
  // IMU silent: keep the board alive without it. This also disarms, because imu_ok is false.
  // Signed on purpose: a tick can land between the two reads, which makes the difference slightly negative.
  if ((int32_t)(micros() - last_tick_us) > 10000) {
    HAL_NVIC_DisableIRQ(EXTI2_IRQn);
    static uint32_t t; if (micros() - t >= 1000) { t = micros(); run(false); }
    HAL_NVIC_EnableIRQ(EXTI2_IRQn);
  }

  in.usb_open = CDC_connected();
  uint32_t ms = millis();
  // LED: on = armed, slow blink = ready to arm, fast blink = something stops it (type "status")
  hw::led(flight.armed || (flight.blocks & ~SWITCH_ON ? ms / 100 % 2 : ms / 500 % 2));

  static char line[48]; static uint8_t n = 0;
  while (SerialUSB.available()) {
    char c = SerialUSB.read();
    if (c == '\r' || c == '\n') { line[n] = 0; n = 0; command(line); if (c == '\r') con.print("> "); }
    else if (c == 8 || c == 127) { if (n) n--; }
    else if (n < sizeof line - 1) line[n++] = c;
  }
  static uint32_t shown = 0;
  if (live >= 3) {
    if (flight.pots.done) { show_pots(); con.println(); flight.pots.done = false; if (live == 4) live = 0; }
    else if (live == 3 && flight.bench == Flight::IDLE && !begin_pots()) live = 0;
  } else if (live && ms - shown > 250) { shown = ms; live == 1 ? show_imu() : show_rx(); }
}
