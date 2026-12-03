// Native-test-only authorization policy. No hardware TX or CAN decoding.
// Each flag represents independently validated observations, NOT host requests.
// A vehicle adapter must establish signal authenticity, freshness and bounds.
// The 500 ms window is a synthetic test parameter, not a vehicle safety limit.
#define DNGA_AUTH_TEST_ACK_WINDOW_MS 500U

typedef struct {
  bool armed;
  bool release_seen;
  bool request_seen;
  bool pending_ack;
  uint32_t release_ms;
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
  uint32_t now_ms;
} DngaAuthInputs;

static bool dnga_auth_step(DngaAuthState *state, DngaAuthInputs input) {
  const bool healthy = input.inputs_verified && input.inputs_fresh &&
    !input.cancel && !input.brake && !input.gas && !input.driver_override && !input.fault;
  if (!healthy || (state->armed && !input.ecu_engaged)) {
    *state = (DngaAuthState){0};
    return false;
  }
  if (state->pending_ack) {
    // Never use a late ACK or a second held request to re-arm.
    if ((uint32_t)(input.now_ms - state->release_ms) > DNGA_AUTH_TEST_ACK_WINDOW_MS ||
        input.physical_request) {
      *state = (DngaAuthState){0};
      return false;
    }
    if (input.ecu_engaged) {
      state->armed = true;
      state->pending_ack = false;
    }
    return state->armed;
  }
  if (!input.physical_request) {
    if (state->release_seen && state->request_seen && !state->armed) {
      if (input.ecu_engaged) {
        state->armed = true;
      } else {
        state->pending_ack = true;
        state->release_ms = input.now_ms;
      }
    }
    state->release_seen = true;
    state->request_seen = false;
  } else if (state->release_seen) {
    state->request_seen = true;
  }
  return state->armed;
}
