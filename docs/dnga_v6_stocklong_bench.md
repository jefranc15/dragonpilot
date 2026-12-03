# V6-derived stock-longitudinal development candidate

Requested target: OP lateral, Toyota stock longitudinal, OP longitudinal shadow diagnostics.

Inspected source: v6.0/panda/board/safety/safety_toyota.h. The legacy model is registered as ID 2. It allows host steering and longitudinal messages and suppresses the original camera steering, brake, ACC and HUD messages. It sets controls_allowed=true both at init and on RX, with no monitored RX list. A simple modification of its forwarding list is not sufficient to validate independent steering safety.

Model 30 is a separate, non-selected bench candidate. It inherits the V6 raw front wheel-speed observation (bus and length checked; no checksum or vehicle validation claimed), the V7.2 read-only RX behavior, unconditional host TX denial, and full factory forwarding. It does not inherit V6's TX allowlist or camera blocklist. The wheel-speed observation is not used as authorization.

Existing V7.2 model 29 selection, controller, factory ACC, brake/pump/curve shadow and steer ratio are unchanged. Model 28 and legacy mode 2 are not modified. Model 30 is not an active steering implementation. Native tests exercise the new hook and verify that the old V6 message list cannot bypass host TX denial or suppress factory messages.

Release blockers: validate EPS steering envelope, independent engagement and override, message integrity and timing, and actual relay/heartbeat/factory AEB behavior before any live steering implementation. Neither model 29 nor 30 is road-qualified.
