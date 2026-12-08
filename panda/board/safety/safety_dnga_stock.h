// DNGA HEV V7 stock-longitudinal prototype.
//
// Factory camera owns 0x271 (brake), 0x273 (ACC target/mode), and 0x274 (HUD).
// Openpilot may transmit only 0x1D0 steering. No braking strength
// modifications or synthetic leads are permitted.
//
// Deliberate exceptions to "forward OEM messages unchanged", all confined
// to HUD 0x274:
//   - HOLD_WARNING (byte 2 bit 2, DBC start bit 18) — single-beep hold
//     warning.
//   - Undocumented byte 3 bit 3 (DBC bit 27) and byte 4 bit 6 (DBC bit 38) —
//     observed to set together ~3s before the camera clears LKAS_SET/
//     LKAS_ENGAGED; believed to drive the "2-beep"/continuous-beep
//     escalation.
// All three are cleared and the checksum (byte 7) is recomputed. Every
// other bit of 0x274, and every other OEM message, is untouched.
//
// LKAS_SET and LKAS_ENGAGED (byte 2 bit 3 / byte 3 bit 6) are deliberately
// NOT masked. Those bits reflect the camera's live LKAS-availability
// decision and feed both the dash and openpilot's own CAN ingestion through
// this same packet; masking them would misrepresent camera state to
// openpilot itself, not just to the driver.
//
// This masking is cosmetic/audible only: it does not change whatever
// internal condition the camera is tracking to decide hands are off, and
// does not prevent LKAS_SET/LKAS_ENGAGED from clearing on their own.
// Openpilot driver monitoring is responsible for driver attention
// regardless of what reaches the stock HUD.
//
// WARNING: bench/HIL validation required for the vehicle-specific safety
// envelope, steering torque limits and OEM camera forwarding. This safety
// hook deliberately cannot transmit longitudinal requests.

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
  // Toyota-style: addr bytes + length + data[0..6], truncated to 8 bits.
  uint16_t sum = (DNGA_HUD_ADDR >> 8) + (DNGA_HUD_ADDR & 0xFFU) + 8U;
  for (uint8_t i = 0U; i < DNGA_HUD_CHECKSUM_BYTE; i++) {
    sum += p->data[i];
  }
  return (uint8_t)(sum & 0xFFU);
}

static int dnga_stock_rx_hook(CANPacket_t *to_push) {
  UNUSED(to_push);
  // Retains existing DNGA lateral gating behavior for offline development.
  // Production use requires proper tested RX checks and controls_allowed
  // conditions; do not treat this as road-qualified.
  return 1;
}

static int dnga_stock_tx_hook(CANPacket_t *to_send) {
  // A distinct Panda safety ID is used so an old V6 Panda cannot silently
  // accept V7 stocklong mode. Deny ACC and HUD replacements completely.
  return GET_ADDR(to_send) == 0x1D0 && GET_BUS(to_send) == 0;
}

static int dnga_stock_fwd_hook(int bus_num, CANPacket_t *to_fwd) {
  if (bus_num == 0) {
    return 2;  // Powertrain to camera.
  }
  if (bus_num == 2) {
    int addr = GET_ADDR(to_fwd);

    // Replace OEM steering 0x1D0.
    if (addr == 0x1D0) {
      return -1;
    }

    // Forward HUD 0x274 with HOLD_WARNING and the two undocumented
    // escalation bits masked. LKAS_SET and LKAS_ENGAGED pass through
    // unchanged. Frames with none of the masked bits set pass through
    // byte-for-byte unchanged.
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

    // Forward all other OEM messages, including brake 0x271 and
    // target 0x273, unchanged.
    return 0;
  }
  return -1;
}

static const addr_checks *dnga_stock_init(int16_t param) {
  UNUSED(param);
  controls_allowed = true;  // Pre-existing DNGA steering latch model.
  return &dnga_rx_checks;
}

const safety_hooks dnga_stock_hooks = {
  .init = dnga_stock_init,
  .rx = dnga_stock_rx_hook,
  .tx = dnga_stock_tx_hook,
  .tx_lin = nooutput_tx_lin_hook,
  .fwd = dnga_stock_fwd_hook,
};