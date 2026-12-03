// Native-test-only authorization policy. No hardware TX or CAN decoding.
// Each flag represents independently validated observations, NOT host requests.
// A vehicle adapter must establish signal authenticity, freshness and bounds.
typedef struct {
  bool armed;
  bool release_seen;
  bool request_seen;
} DngaAuthState;

typedef struct {
  bool inputs_verified;
  bool inputs_fresh;
  bool ecu_engaged;
  bool physical_request;
  bool cancel;
  bool brake;
  bool gas;
  bool driver_override;
  bool fault;
} DngaAuthInputs;

static bool dnga_auth_step(DngaAuthState *state, DngaAuthInputs input) {
  const bool healthy = input.inputs_verified && input.inputs_fresh &&
    input.ecu_engaged && !input.cancel && !input.brake && !input.gas &&
    !input.driver_override && !input.fault;
  if (!healthy) {
    state->armed = false;
    state->release_seen = false;
    state->request_seen = false;
    return false;
  }
  // Observe a fresh released button after startup or a fault. A held
  // button cannot rearm when an override clears or an ECU state recovers.
  if (!input.physical_request) {
    if (state->release_seen && state->request_seen) {
      state->armed = true;
    }
    state->release_seen = true;
    state->request_seen = false;
  } else if (state->release_seen) {
    state->request_seen = true;
  }
  return state->armed;
}
