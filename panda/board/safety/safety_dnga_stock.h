// DNGA_STOCK_GUARD255 R10 — isolated bench baseline only.
// No host actuation is authorized until independent engagement, driver
// override, steering limits, RX integrity and physical handoff are validated.
// All OEM traffic, including steering and HUD warnings, is unmodified.
// This is not a road-qualified safety model.
static const addr_checks dnga_guard255_bench_rx_checks = {
  .check = NULL,
  .len = 0,
};

static int dnga_stock_rx_hook(CANPacket_t *to_push) {
  UNUSED(to_push);
  controls_allowed = false;
  return 1;
}

static int dnga_stock_tx_hook(CANPacket_t *to_send) {
  UNUSED(to_send);
  return 0;
}

static int dnga_stock_fwd_hook(int bus_num, CANPacket_t *to_fwd) {
  UNUSED(to_fwd);
  if (bus_num == 0) {
    return 2;
  }
  if (bus_num == 2) {
    return 0;
  }
  return -1;
}

static const addr_checks *dnga_stock_init(int16_t param) {
  UNUSED(param);
  controls_allowed = false;
  return &dnga_guard255_bench_rx_checks;
}

const safety_hooks dnga_stock_hooks = {
  .init = dnga_stock_init,
  .rx = dnga_stock_rx_hook,
  .tx = dnga_stock_tx_hook,
  .tx_lin = nooutput_tx_lin_hook,
  .fwd = dnga_stock_fwd_hook,
};
