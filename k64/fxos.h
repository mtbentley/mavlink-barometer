// FRDM-K64F U8 (FRDMK64FUG table 5); K64P144M120SF5RM rev 2, ch. 51.
#define I2C0_C1 REG8(0x40066002)
#define I2C0_S REG8(0x40066003)
#define I2C0_D REG8(0x40066004)

enum {
  i2c_en = 0x80,
  i2c_mst = 0x20,
  i2c_tx = 0x10,
  i2c_txak = 0x08,
  i2c_rsta = 0x04,
  i2c_busy = 0x20,
  i2c_arbl = 0x10,
  i2c_iicif = 0x02,
  i2c_rxak = 0x01,
  // At least 250 us of polling for a ~96 us byte, independent of SysTick.
  i2c_polls = core_hz / 4000,
  fxos_address = 0x1d
};

static bool i2c_idle(void) {
  for (unsigned left = i2c_polls; left; --left)
    if (!(I2C0_S & i2c_busy))
      return true;
  return false;
}

static bool i2c_wait_byte(bool transmitting) {
  for (unsigned left = i2c_polls; left; --left) {
    uint8_t status = I2C0_S;
    if (status & i2c_iicif) {
      I2C0_S = i2c_iicif; // write one to clear
      if (!(status & i2c_arbl) && !(transmitting && (status & i2c_rxak)))
        return true;
      break;
    }
  }
  I2C0_C1 = i2c_en; // STOP if still master
  return false;
}

static bool i2c_send(uint8_t byte) {
  I2C0_D = byte;
  return i2c_wait_byte(true);
}

static bool fxos_select(uint8_t reg) {
  if (!i2c_idle())
    return false;
  I2C0_S = i2c_arbl | i2c_iicif;
  I2C0_C1 = i2c_en | i2c_tx;
  I2C0_C1 = i2c_en | i2c_tx | i2c_mst; // START
  return i2c_send(fxos_address << 1) && i2c_send(reg);
}

static bool fxos_write_reg(uint8_t reg, uint8_t value) {
  if (!fxos_select(reg) || !i2c_send(value))
    return false;
  I2C0_C1 = i2c_en;
  return i2c_idle();
}

static bool fxos_read_regs(uint8_t reg, uint8_t *data, unsigned n) {
  if (!fxos_select(reg))
    return false;
  I2C0_C1 = i2c_en | i2c_tx | i2c_mst | i2c_rsta;
  if (!i2c_send((fxos_address << 1) | 1))
    return false;

  // Fig. 51-54: reading D starts the next byte. NACK the last one and
  // clear MST before collecting it so we don't start an extra transfer.
  I2C0_C1 = i2c_en | i2c_mst | (n == 1 ? i2c_txak : 0);
  (void)I2C0_D;
  for (; n; --n) {
    if (!i2c_wait_byte(false))
      return false;
    if (n == 2)
      I2C0_C1 = i2c_en | i2c_mst | i2c_txak;
    if (n == 1)
      I2C0_C1 = i2c_en;
    *data++ = I2C0_D;
  }
  return i2c_idle();
}

// Call after the sensor's 1 ms power-on boot interval (FXOS8700CQ table 6).
static bool fxos_init(void) {
  REG32(0x40048038) |= (1u << 13) | (1u << 11); // SCGC5: PORTE, PORTC
  REG32(0x40048034) |= 1u << 6;                 // SCGC4: I2C0
  REG32(0x4004d060) = (5u << 8) | (1u << 5);    // PTE24 ALT5 SCL, open drain
  REG32(0x4004d064) = (5u << 8) | (1u << 5);    // PTE25 ALT5 SDA, board pullups
  REG32(0x4004b034) = 1u << 8;                  // PTC13 GPIO input: INT2
  I2C0_C1 = 0;
  REG8(0x40066001) = 0x22; // F: reset bus clock / 224 = 93.6 kHz (table 51-54)
  I2C0_C1 = i2c_en;

  uint8_t id;
  if (!fxos_read_regs(0x0d, &id, 1) || id != 0xc7 || !fxos_write_reg(0x2a, 0))
    return false;

  // The sensor may still be active after an MCU reset. Allow the 300 ms
  // standby transition (section 14.17.1): each SYSMOD read takes 36 clocks.
  for (unsigned left = 1024; left; --left) {
    uint8_t mode;
    if (!fxos_read_regs(0x0b, &mode, 1))
      return false;
    if (!(mode & 3))
      return fxos_write_reg(0x0e, 0x00) && // XYZ_DATA_CFG: +/-2 g
             fxos_write_reg(0x5b, 0x03) && // M_CTRL_REG1: hybrid, minimum OSR
             fxos_write_reg(0x5c, 0x20) && // M_CTRL_REG2: burst 0x06 -> 0x33
             fxos_write_reg(0x2c, 0x00) && // CTRL_REG3: active-low push-pull
             fxos_write_reg(0x2d, 0x01) && // CTRL_REG4: enable data ready
             fxos_write_reg(0x2e, 0x00) && // CTRL_REG5: route to INT2
             fxos_write_reg(0x2a, 0x21);   // CTRL_REG1: active, 25 Hz hybrid
  }
  return false;
}

// FXOS8700CQER E2: service INT2 promptly instead of polling over I2C
// during a magnetic conversion, which can introduce large measurement errors.
static bool fxos_ready(void) { return !(REG32(0x400ff090) & (1u << 13)); }

static int16_t fxos_word(const uint8_t *p) {
  return (int16_t)((p[0] << 8) | p[1]);
}

static bool fxos_read(int16_t accel[3], int16_t mag[3]) {
  uint8_t status, data[12];
  // Require ZYXDR for both sensors before consuming either sample.
  if (!fxos_read_regs(0x00, &status, 1) || !(status & 8) ||
      !fxos_read_regs(0x32, &status, 1) || !(status & 8) ||
      !fxos_read_regs(0x01, data, sizeof data))
    return false;

  for (unsigned i = 0; i < 3; ++i) {
    // 4096 counts/g, left-justified by two bits. Round to nearest mg.
    int scaled = fxos_word(data + 2 * i) * 1000;
    accel[i] = (scaled + (scaled < 0 ? -8192 : 8192)) / 16384;
    mag[i] = fxos_word(data + 6 + 2 * i); // 0.1 uT/count = 1 mG/count
  }
  return true;
}
