// V6-derived DNGA stock-longitudinal BENCH candidate, safety ID 30.
// V6's wheel-speed observation and bus topology are retained as hypotheses.
// Its unconditional controls_allowed and host ACC whitelist are NOT inherited.
// This mode is not selected by CarInterface and never authorizes host TX.

static uint32_t dnga_v6_stocklong_wheelspeed_raw = 0U;
static bool dnga_v6_stocklong_wheelspeed_known = false;

static int dnga_v6_stocklong_bench_rx_hook(CANPacket_t *m) {
  // DBC WHEELSPEED_F 7|24@0+: raw observation, no integrity claim.
  if ((GET_BUS(m) == 0) && (GET_ADDR(m) == 0x1A0U)) {
    dnga_v6_stocklong_wheelspeed_known = GET_LEN(m) == 8;
    dnga_v6_stocklong_wheelspeed_raw = 0U;
    if (dnga_v6_stocklong_wheelspeed_known) {
      dnga_v6_stocklong_wheelspeed_raw = ((uint32_t)GET_BYTE(m, 0) << 16) |
        ((uint32_t)GET_BYTE(m, 1) << 8) | (uint32_t)GET_BYTE(m, 2);
    }
  }
  // Keep the V7.2 observation/deny policy; wheel speed cannot authorize TX.
  const int valid = dnga_v72_rx_hook(m);
  // No trusted engagement adapter yet. An arbitrary RX frame cannot arm.
  controls_allowed = false;
  return valid;
}

static const addr_checks *dnga_v6_stocklong_bench_init(int16_t param) {
  dnga_v6_stocklong_wheelspeed_raw = 0U;
  dnga_v6_stocklong_wheelspeed_known = false;
  return dnga_v72_init(param);
}

const safety_hooks dnga_v6_stocklong_bench_hooks = {
  .init = dnga_v6_stocklong_bench_init,
  .rx = dnga_v6_stocklong_bench_rx_hook,
  .tx = dnga_v72_tx_hook,
  .tx_lin = nooutput_tx_lin_hook,
  .fwd = dnga_v72_fwd_hook,
};
