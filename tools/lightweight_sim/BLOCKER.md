# Unresolved fidelity blockers

The requested validation is not complete. The production executor reached
`CHAIN_LAUNCH_FAILED` before a replacement cycle, so the deadline-fix cascade
cannot be assessed from this prototype. The synthetic backend also does not yet
reproduce all of the production ArduPilot interface: its return-to-spawn and
emergency landing are simplified and do not run the backend's guarded RTS and
open-ground logic. It has no pad recharge, and fake heartbeat handling has not
been validated against the real interface. The production orchestrator guards
were not changed, but that does **not** establish that all backend safety checks
were retained. In particular, a LAND mode during simulated recovery caused
operator-takeover detections, so the recovery and battery findings cannot be
attributed to the production fix.

The virtual clock also turns wall watchdogs into simulation-time watchdogs and
cannot reproduce scheduling stalls. The HTML communication edges are a range
visualisation, not the production relay state. The simulator does not yet
capture every per-tick chain/recharge state, report all requested events, or
independently determine cascades. A validated replacement needs faithful
ArduPilot command, guarded-return and heartbeat behavior, recharge, and a
clear distinction between wall watchdog time and accelerated mission time.
No production architectural change has been shown to be necessary; these are
unresolved simulator integration and fidelity issues. Do not use this prototype
as an acceptance test or to disable safety checks.
