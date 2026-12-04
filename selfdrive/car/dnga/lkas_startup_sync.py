"""Conservative host LKAS startup synchronization, no CAN encoding or TX.

Factory HUD state is a readiness observation, not independent EPS authority.
Never synthesize a cruise engagement event. The effective latch is an inhibit
on the existing controller; missing or stale observations fail closed.
"""
MAX_AGE_TICKS = 15
STARTUP_SAMPLES = 3


def fresh(tick, received):
  return 0 <= tick - received <= MAX_AGE_TICKS


class LkasStartupSync:
  def __init__(self):
    self.initialized = False
    self.local_latch = False
    self.armed = False
    self.button_seen = False
    self.last_hud_tick = None
    self.stable_ready = None
    self.stable_count = 0
    self.reason = "startup_wait"

  def _reset_samples(self):
    self.last_hud_tick = None
    self.stable_ready = None
    self.stable_count = 0

  def update(self, tick, hud_tick, hud_ready, acc_tick, acc_enabled, button_pressed):
    hud_fresh = hud_ready is not None and fresh(tick, hud_tick)
    acc_fresh = acc_enabled is not None and fresh(tick, acc_tick)
    button_pressed = bool(button_pressed)

    if not self.initialized:
      # Require explicit, fresh OEM *inactive* intent, not merely a false
      # derived cruiseState.enabled or an absent/invalid ACC frame.
      if not hud_fresh or not acc_fresh or acc_enabled or button_pressed:
        self._reset_samples()
        self.reason = ("startup_wait_camera" if not hud_fresh or not acc_fresh else
                       "startup_wait_acc_inactive" if acc_enabled else
                       "startup_wait_button_release")
        return False
      if hud_tick != self.last_hud_tick:
        self.last_hud_tick = hud_tick
        if self.stable_ready != bool(hud_ready):
          self.stable_ready = bool(hud_ready)
          self.stable_count = 0
        self.stable_count += 1
      if self.stable_count < STARTUP_SAMPLES:
        self.reason = "startup_wait_stable_hud"
        return False

      # One-time alignment of the local preference before a new ACC engage.
      # A factory HUD that is off starts with OP inhibited.
      self.initialized = True
      self.local_latch = bool(hud_ready)
      self.button_seen = False
    else:
      # Preserve the existing explicit LKAS button-release toggle after init.
      if button_pressed:
        self.button_seen = True
      elif self.button_seen:
        self.local_latch = not self.local_latch
        self.button_seen = False

    # Additional vetoes only. Loss of camera observations or readiness clears
    # the arm; recovering a HUD bit during active ACC cannot re-arm steering.
    if not hud_fresh or not acc_fresh:
      self.armed = False
      self.reason = "camera_status_missing_or_stale"
    elif not self.local_latch:
      self.armed = False
      self.reason = "local_lkas_off"
    elif not hud_ready:
      self.armed = False
      self.reason = "factory_lkas_not_ready"
    elif not self.armed:
      if not acc_enabled and not button_pressed:
        self.armed = True
        self.reason = "ready_for_new_acc_engagement"
      else:
        self.reason = "wait_acc_inactive_before_rearm"
    else:
      self.reason = "ready"

    return self.armed
