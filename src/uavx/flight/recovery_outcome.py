"""Evidence that a disarmed fleet still needs operator attention."""


def needs_attention(reason, timeline):
    timeline = timeline or {}
    reasons = (reason, timeline.get("termination_before_recovery"),
               (timeline.get("stop") or {}).get("reason"))
    if any(isinstance(r, str) and (r.startswith("SAFETY_") or "VIOLATION" in r)
           for r in reasons):
        return True
    if timeline.get("operator_interventions"):
        return True
    for record in (timeline.get("recovery_states") or {}).values():
        if record.get("state") in ("BLOCKED", "OPERATOR_OVERRIDE") or "OPERATOR_OVERRIDE" in record.get("reason", ""):
            return True
    return any("crash:" in str(event.get("text", "")).lower()
               for event in timeline.get("autopilot_failsafe_log", []) if isinstance(event, dict))
