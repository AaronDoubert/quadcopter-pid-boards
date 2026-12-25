#include "hw.h"

namespace hw {
float vg = 2.5f, vbat = 0, current_v = 0;
volatile uint32_t dac_errors = 0;
uint8_t imu_id = 0, dac_found = 0;

static void pin(GPIO_TypeDef *port, uint32_t pins, uint32_t mode, uint32_t af = 0, uint32_t speed = GPIO_SPEED_FREQ_LOW) {
  GPIO_InitTypeDef g = {};
  g.Pin = pins; g.Mode = mode; g.Pull = GPIO_NOPULL; g.Speed = speed; g.Alternate = af;   // no pull-ups: some lines are pulled to 5 V
  HAL_GPIO_Init(port, &g);
}

// ---------------------------------------------------------------- reset into the USB loader
static constexpr uint32_t DFU_MAGIC = 0xD5F0B007;
static void backup_access() {
  RCC->APB1ENR1 |= RCC_APB1ENR1_PWREN | RCC_APB1ENR1_RTCAPBEN; (void)RCC->APB1ENR1;
  PWR->CR1 |= PWR_CR1_DBP;
}
void reboot(bool to_usb_loader) {
  if (to_usb_loader) { backup_access(); TAMP->BKP0R = DFU_MAGIC; }
  __DSB(); NVIC_SystemReset();
}
// Runs right after reset, before the clocks or any peripheral are set up
static void maybe_usb_loader() {
  backup_access();
  if (TAMP->BKP0R != DFU_MAGIC) return;
  TAMP->BKP0R = 0;
  RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN; (void)RCC->APB2ENR;
  SYSCFG->MEMRMP = 1;                                            // system flash at address 0
  SCB->VTOR = 0;
  const uint32_t *rom = (const uint32_t *)0x1FFF0000;
  uint32_t sp = rom[0], pc = rom[1];
  __asm volatile("msr msp, %0\n bx %1" :: "r"(sp), "r"(pc));
}
__attribute__((section(".preinit_array"), used)) static void (*const preinit)() = maybe_usb_loader;

// ---------------------------------------------------------------- outputs
void esc_write(const float us[4]) {
  volatile uint32_t *ccr[4] = {&TIM2->CCR1, &TIM2->CCR2, &TIM2->CCR3, &TIM2->CCR4};
  for (int i = 0; i < 4; i++) *ccr[i] = (uint32_t)(us[i] * 170.0f);   // latched at the next pulse, so pulses never glitch
}
void integrators(bool run) { GPIOB->BSRR = run ? GPIO_BSRR_BR12 : GPIO_BSRR_BS12; }  // open drain: low = run, released = held at zero
void led(bool on) { GPIOC->BSRR = on ? GPIO_BSRR_BR13 : GPIO_BSRR_BS13; }

void boot() {
  __HAL_RCC_PWR_CLK_ENABLE(); PWR->CR3 |= PWR_CR3_UCPD_DBDIS;   // PA9 high would otherwise pull PB6 down
  __HAL_RCC_GPIOA_CLK_ENABLE(); __HAL_RCC_GPIOB_CLK_ENABLE(); __HAL_RCC_GPIOC_CLK_ENABLE(); __HAL_RCC_GPIOF_CLK_ENABLE();
  integrators(false); led(false);
  pin(GPIOB, GPIO_PIN_12, GPIO_MODE_OUTPUT_OD);
  pin(GPIOC, GPIO_PIN_13, GPIO_MODE_OUTPUT_PP);
  // ESC pulses: 400 Hz, 1/170 us steps
  __HAL_RCC_TIM2_CLK_ENABLE();
  TIM2->PSC = 0; TIM2->ARR = 425000 - 1;
  const float off[4] = {US_OFF, US_OFF, US_OFF, US_OFF}; esc_write(off);
  TIM2->CCMR1 = 6 << TIM_CCMR1_OC1M_Pos | TIM_CCMR1_OC1PE | 6 << TIM_CCMR1_OC2M_Pos | TIM_CCMR1_OC2PE;
  TIM2->CCMR2 = 6 << TIM_CCMR2_OC3M_Pos | TIM_CCMR2_OC3PE | 6 << TIM_CCMR2_OC4M_Pos | TIM_CCMR2_OC4PE;
  TIM2->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E | TIM_CCER_CC4E;
  TIM2->EGR = TIM_EGR_UG;
  TIM2->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
  pin(GPIOA, GPIO_PIN_0 | GPIO_PIN_1, GPIO_MODE_AF_PP, GPIO_AF1_TIM2);
  pin(GPIOB, GPIO_PIN_10 | GPIO_PIN_11, GPIO_MODE_AF_PP, GPIO_AF1_TIM2);
}

// ---------------------------------------------------------------- LSM6DS3TR-C on SPI1, mode 3, 5.3 MHz
static uint8_t spi(uint8_t b) {
  *(volatile uint8_t *)&SPI1->DR = b;
  for (int i = 0; i < 2000 && !(SPI1->SR & SPI_SR_RXNE); i++) {}
  return *(volatile uint8_t *)&SPI1->DR;
}
static void imu_xfer(uint8_t reg, uint8_t *p, int n, bool read) {
  GPIOA->BSRR = GPIO_BSRR_BR4;
  spi(read ? reg | 0x80 : reg);
  while (n--) { uint8_t r = spi(read ? 0 : *p); if (read) *p = r; p++; }
  while (SPI1->SR & SPI_SR_BSY) {}
  GPIOA->BSRR = GPIO_BSRR_BS4;
}
static void imu_set(uint8_t reg, uint8_t v) { imu_xfer(reg, &v, 1, false); delayMicroseconds(2); }

bool imu_begin() {
  GPIOA->BSRR = GPIO_BSRR_BS4;
  pin(GPIOA, GPIO_PIN_4, GPIO_MODE_OUTPUT_PP, 0, GPIO_SPEED_FREQ_MEDIUM);
  pin(GPIOA, GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7, GPIO_MODE_AF_PP, GPIO_AF5_SPI1, GPIO_SPEED_FREQ_MEDIUM);
  __HAL_RCC_SPI1_CLK_ENABLE();
  SPI1->CR2 = 7 << SPI_CR2_DS_Pos | SPI_CR2_FRXTH;
  SPI1->CR1 = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI | SPI_CR1_CPOL | SPI_CR1_CPHA | 4 << SPI_CR1_BR_Pos | SPI_CR1_SPE;
  delay(20);                                                     // sensor start-up is 15 ms
  imu_xfer(0x0F, &imu_id, 1, true);
  if (imu_id != 0x6A) return false;
  imu_set(0x12, 0x01); delay(2);                                 // software reset
  imu_set(0x12, 0x44);                                           // block data update, auto-increment
  imu_set(0x13, 0x06);                                           // SPI only, gyro low-pass on
  imu_set(0x15, 0x02);                                           // gyro low-pass 168 Hz
  imu_set(0x0B, 0x80);                                           // data-ready as a pulse, so a missed one can't stall the loop
  imu_set(0x10, 0x8C);                                           // accelerometer 1.66 kHz, +-8 g
  imu_set(0x11, 0x8C);                                           // gyro 1.66 kHz, +-2000 deg/s
  imu_set(0x0D, 0x02);                                           // gyro data-ready on INT1
  uint8_t back = 0; imu_xfer(0x11, &back, 1, true);
  return back == 0x8C;
}

bool imu_read(float gyro[3], float acc[3]) {
  int16_t d[6]; static int16_t last[6]; static int same = 0;
  imu_xfer(0x22, (uint8_t *)d, 12, true);
  same = memcmp(d, last, sizeof d) ? 0 : same + 1;               // real data always has some noise
  memcpy(last, d, sizeof d);
  // On this board the sensor's Y points forward, X right and Z up. Body axes are x forward, y right, z down.
  gyro[0] = d[1] * 0.070f; gyro[1] = d[0] * 0.070f; gyro[2] = -d[2] * 0.070f;
  acc[0] = d[4] * 0.244e-3f; acc[1] = d[3] * 0.244e-3f; acc[2] = -d[5] * 0.244e-3f;
  return same < 20;
}

// ---------------------------------------------------------------- two MCP4728 DACs, one I2C bus each, 400 kHz, interrupt driven
struct Bus {
  I2C_TypeDef *i2c; GPIO_TypeDef *scl_p; uint16_t scl; GPIO_TypeDef *sda_p; uint16_t sda; uint8_t scl_af, sda_af;
  uint8_t buf[24]; volatile uint8_t i; volatile bool busy, failed;
  void irq() {
    uint32_t s = i2c->ISR;
    if (s & I2C_ISR_RXNE) { uint8_t b = i2c->RXDR; if (i < sizeof buf) buf[i++] = b; }
    if ((s & I2C_ISR_TXIS)) i2c->TXDR = i < sizeof buf ? buf[i++] : 0;
    if (s & (I2C_ISR_NACKF | I2C_ISR_BERR | I2C_ISR_ARLO)) { i2c->ICR = I2C_ICR_NACKCF | I2C_ICR_BERRCF | I2C_ICR_ARLOCF; failed = true; if (!(s & I2C_ISR_NACKF)) busy = false; }
    if (s & I2C_ISR_STOPF) { i2c->ICR = I2C_ICR_STOPCF; i2c->ISR = I2C_ISR_TXE; busy = false; }
  }
  void start(int n, bool read) {
    i = 0; failed = false; busy = true;
    i2c->CR2 = 0x60 << 1 | (uint32_t)n << I2C_CR2_NBYTES_Pos | I2C_CR2_AUTOEND | (read ? I2C_CR2_RD_WRN : 0) | I2C_CR2_START;
  }
  bool wait() { uint32_t t = micros(); while (busy) if (micros() - t > 3000) { recover(); return false; } return !failed; }
  void enable() {
    i2c->CR1 = 0;
    i2c->TIMINGR = 0x10320309;                                   // 400 kHz from the 16 MHz clock (reference manual table)
    i2c->CR1 = I2C_CR1_TXIE | I2C_CR1_RXIE | I2C_CR1_NACKIE | I2C_CR1_STOPIE | I2C_CR1_ERRIE | I2C_CR1_PE;
  }
  void recover() {                                               // a DAC stuck mid-byte lets go after nine clocks
    i2c->CR1 = 0; busy = false; failed = true;
    scl_p->BSRR = scl; sda_p->BSRR = sda;
    pin(scl_p, scl, GPIO_MODE_OUTPUT_OD); pin(sda_p, sda, GPIO_MODE_OUTPUT_OD);
    for (int k = 0; k < 9; k++) { scl_p->BSRR = (uint32_t)scl << 16; delayMicroseconds(2); scl_p->BSRR = scl; delayMicroseconds(2); }
    sda_p->BSRR = (uint32_t)sda << 16; delayMicroseconds(2); sda_p->BSRR = sda; delayMicroseconds(2);   // stop
    pins(); enable();
  }
  void pins() { pin(scl_p, scl, GPIO_MODE_AF_OD, scl_af); pin(sda_p, sda, GPIO_MODE_AF_OD, sda_af); }
};
static Bus bus[2] = {{I2C3, GPIOA, GPIO_PIN_8, GPIOB, GPIO_PIN_5, GPIO_AF2_I2C3, GPIO_AF8_I2C3, {}, 0, false, false},
                     {I2C2, GPIOA, GPIO_PIN_9, GPIOF, GPIO_PIN_0, GPIO_AF4_I2C2, GPIO_AF4_I2C2, {}, 0, false, false}};

bool dacs_begin() {
  __HAL_RCC_I2C2_CONFIG(RCC_I2C2CLKSOURCE_HSI); __HAL_RCC_I2C3_CONFIG(RCC_I2C3CLKSOURCE_HSI);
  __HAL_RCC_I2C2_CLK_ENABLE(); __HAL_RCC_I2C3_CLK_ENABLE();
  for (IRQn_Type q : {I2C2_EV_IRQn, I2C2_ER_IRQn, I2C3_EV_IRQn, I2C3_ER_IRQn}) { HAL_NVIC_SetPriority(q, 3, 0); HAL_NVIC_EnableIRQ(q); }
  dac_found = 0;
  for (int k = 0; k < 2; k++) {
    Bus &b = bus[k];
    b.pins(); b.enable();
    b.start(24, true);
    if (!b.wait()) { delay(1); b.start(24, true); if (!b.wait()) continue; }
    // Six bytes per channel: live register, then stored value. Stored must be: VDD reference, normal power, code 2048.
    bool stored = true;
    for (int c = 0; c < 4; c++) stored &= b.buf[6 * c + 4] == 0x08 && b.buf[6 * c + 5] == 0x00;
    if (!stored) {                                               // happens once, on a new board
      const uint8_t w[9] = {0x50, 8, 0, 8, 0, 8, 0, 8, 0};       // all four channels, registers and memory
      memcpy(b.buf, w, 9); b.start(9, false);
      if (!b.wait()) continue;
      delay(60);
    }
    b.buf[0] = 0x80; b.start(1, false);                          // VDD as the reference on all channels
    if (!b.wait()) continue;
    for (int c = 0; c < 4; c++) { b.buf[2 * c] = 8; b.buf[2 * c + 1] = 0; }
    b.start(8, false);
    if (!b.wait()) continue;
    b.start(24, true);
    if (!b.wait()) continue;
    bool good = true;
    for (int c = 0; c < 4; c++) good &= b.buf[6 * c + 1] == 0x08 && b.buf[6 * c + 2] == 0x00;
    if (good) dac_found |= 1 << k;
  }
  return dac_found == 3;
}

bool dacs_send(const float v[D_COUNT], float vg_now) {
  float per_volt = 2048.0f / (vg_now > 2.2f && vg_now < 2.65f ? vg_now : 2.5f);   // +5VA is twice VG
  static uint32_t started[2]; bool ok = true;
  for (int k = 0; k < 2; k++) {
    Bus &b = bus[k];
    if (b.busy) {
      if (micros() - started[k] < 2000) { ok = false; dac_errors++; continue; }
      b.recover();
    }
    if (b.failed) { ok = false; dac_errors++; }
    for (int c = 0; c < 4; c++) {
      int code = (int)lroundf(2048.0f + v[4 * k + c] * per_volt);
      code = constrain(code, 0, 4095);
      b.buf[2 * c] = code >> 8; b.buf[2 * c + 1] = code & 0xFF;  // "fast write": the four channels in order
    }
    started[k] = micros(); b.start(8, false);
  }
  return ok;
}

// ---------------------------------------------------------------- ADC: 16 samples per reading
static void adc_on(ADC_TypeDef *a) {
  a->CR = 0; a->CR = ADC_CR_ADVREGEN; delayMicroseconds(30);
  a->CR |= ADC_CR_ADCAL; while (a->CR & ADC_CR_ADCAL) {}
  delayMicroseconds(5);
  a->ISR = ADC_ISR_ADRDY; a->CR |= ADC_CR_ADEN; while (!(a->ISR & ADC_ISR_ADRDY)) {}
  a->CFGR = ADC_CFGR_OVRMOD;
  a->CFGR2 = ADC_CFGR2_ROVSE | 3 << ADC_CFGR2_OVSR_Pos;          // sum of 16
  a->SMPR1 = 0x24924924 & 0x3FFFFFFF; a->SMPR2 = 0x04924924;     // 47.5 clocks on every channel
}
static void adc_start(ADC_TypeDef *a, int ch) { a->SQR1 = (uint32_t)ch << ADC_SQR1_SQ1_Pos; a->ISR = ADC_ISR_EOC; a->CR |= ADC_CR_ADSTART; }
static float adc_volts(ADC_TypeDef *a) {
  for (int i = 0; i < 20000 && !(a->ISR & ADC_ISR_EOC); i++) {}
  return a->DR * (3.3f / 65520.0f);
}
void adc_begin() {
  pin(GPIOA, GPIO_PIN_2 | GPIO_PIN_3, GPIO_MODE_ANALOG);
  pin(GPIOB, GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_14 | GPIO_PIN_15, GPIO_MODE_ANALOG);
  __HAL_RCC_ADC12_CLK_ENABLE();
  ADC12_COMMON->CCR = 3 << ADC_CCR_CKMODE_Pos;                   // 170 / 4 = 42.5 MHz
  adc_on(ADC1); adc_on(ADC2);
  adc_start(ADC1, 4); vg = adc_volts(ADC1);
  adc_start(ADC1, 12); vbat = adc_volts(ADC1) * 11;
}
void adc_read(float u[3]) {
  adc_start(ADC1, 3); adc_start(ADC2, 15);                       // roll and yaw together
  float r = adc_volts(ADC1), y = adc_volts(ADC2);
  adc_start(ADC1, 5); float p = adc_volts(ADC1);                 // pitch
  static uint8_t turn = 0;                                       // the slow ones take turns
  adc_start(ADC1, turn == 0 ? 4 : turn == 1 ? 12 : 15); float x = adc_volts(ADC1);
  if (turn == 0) vg += 0.02f * (x - vg);
  else if (turn == 1) vbat += 0.02f * (x * 11 - vbat);
  else current_v += 0.02f * (x - current_v);
  turn = (turn + 1) % 3;
  u[0] = r / 0.6f - vg; u[1] = p / 0.6f - vg; u[2] = y / 0.6f - vg;
}

// ---------------------------------------------------------------- watchdog: 100 ms, then reset (motors stop)
void watchdog_start() {
  IWDG->KR = 0xCCCC; IWDG->KR = 0x5555; IWDG->PR = 3; IWDG->RLR = 100;
  while (IWDG->SR) {}
  IWDG->KR = 0xAAAA;
}
void watchdog_kick() { IWDG->KR = 0xAAAA; }
}  // namespace hw

extern "C" {
void I2C3_EV_IRQHandler() { hw::bus[0].irq(); }
void I2C3_ER_IRQHandler() { hw::bus[0].irq(); }
void I2C2_EV_IRQHandler() { hw::bus[1].irq(); }
void I2C2_ER_IRQHandler() { hw::bus[1].irq(); }
}
