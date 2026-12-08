#define DNGA_HUD_ADDR            0x274U
#define DNGA_HUD_CHECKSUM_BYTE   7U

// byte 2
#define DNGA_HOLD_WARNING_BYTE   2U
#define DNGA_HOLD_WARNING_MASK   (1U << 2)  // DBC HOLD_WARNING: 18|1@0+

// byte 3: LKAS_ENGAGED (0x40, untouched) + undocumented bit 27 (0x08)
#define DNGA_B3_MASK_BYTE        3U
#define DNGA_B3_UNDOC_MASK       (1U << 3)  // DBC bit 27, unnamed — part of the 2-beep escalation

// byte 4: lane-detect bits (untouched) + undocumented bit 38 (0x40)
#define DNGA_B4_MASK_BYTE        4U
#define DNGA_B4_UNDOC_MASK       (1U << 6)  // DBC bit 38, unnamed — part of the 2-beep escalation

static uint8_t dnga_hud_checksum(const CANPacket_t *p) {
  uint16_t sum = (DNGA_HUD_ADDR >> 8) + (DNGA_HUD_ADDR & 0xFFU) + 8U;
  for (uint8_t i = 0U; i < DNGA_HUD_CHECKSUM_BYTE; i++) {
    sum += p->data[i];
  }
  return (uint8_t)(sum & 0xFFU);
}

static int dnga_stock_fwd_hook(int bus_num, CANPacket_t *to_fwd) {
  if (bus_num == 0) {
    return 2;  // Powertrain to camera.
  }
  if (bus_num == 2) {
    int addr = GET_ADDR(to_fwd);

    if (addr == 0x1D0) {
      return -1;  // Replace OEM steering.
    }

    if ((addr == (int)DNGA_HUD_ADDR) && (to_fwd->data_len_code == 8U)) {
      bool touched = false;

      if ((to_fwd->data[DNGA_HOLD_WARNING_BYTE] & DNGA_HOLD_WARNING_MASK) != 0U) {
        to_fwd->data[DNGA_HOLD_WARNING_BYTE] &= (uint8_t)~DNGA_HOLD_WARNING_MASK;
        touched = true;
      }
      if ((to_fwd->data[DNGA_B3_MASK_BYTE] & DNGA_B3_UNDOC_MASK) != 0U) {
        to_fwd->data[DNGA_B3_MASK_BYTE] &= (uint8_t)~DNGA_B3_UNDOC_MASK;
        touched = true;
      }
      if ((to_fwd->data[DNGA_B4_MASK_BYTE] & DNGA_B4_UNDOC_MASK) != 0U) {
        to_fwd->data[DNGA_B4_MASK_BYTE] &= (uint8_t)~DNGA_B4_UNDOC_MASK;
        touched = true;
      }

      if (touched) {
        to_fwd->data[DNGA_HUD_CHECKSUM_BYTE] = dnga_hud_checksum(to_fwd);
      }
    }

    return 0;
  }
  return -1;
}