# P1.8 campaign offline preparation

Runtime **NOT_RUN**; card acceptance **not verified**. See [offline summary](evidence/P1.8_OFFLINE_SUMMARY.txt), [test log](evidence/P1.8_PYTEST.log), and [result](evidence/P1.8_RESULT.json). The configuration preserves the 1 km fence, 20 m separation, budget enforcement and 1200 s battery limit. Geometry comes from the manifest ROI. The two t166u preflight flags are disabled in the phase mission YAML only; code defaults remain enabled.

The 300 s recharge time is an experimental assumption, not a measured or official value. The 3600 s and 20 wave team limits can stop an incomplete campaign; late delivery and safe energy behavior in a real run have not been demonstrated. Two existing camera tests could not bind a socket in the sandbox. Card-specified policy, handoff, and result schema files were absent in this checkout. A separately authorized runtime with a watchdog and pinned binary/config remains necessary.
