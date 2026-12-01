# UAVSim submission log

With mission camera reporting enabled, the reporting directory in the run output contains
`uavsim_logging.jsonl`, one JSON object per line. It is produced alongside the unchanged
`reporting_events.jsonl` internal diary. Read it with any JSON Lines reader, for example
`python -c 'import json,sys; [print(json.loads(line)) for line in sys.stdin]' < uavsim_logging.jsonl`.

Every record has `kind` and `sim_time` in simulated seconds, taken from camera image
header timestamps and the reporting clock derived from them; wall time is never used as
simulation time. `mission` records have `event` (start, end, or abort) and `note`.
The start is recorded at the first camera timestamp available to reporting; the end or
abort uses the last reporting clock timestamp. If no camera timestamp is available, no
invented timestamp or mission record is emitted. A `report` has `vehicle` (the detecting
manifest name), `marker_id`, and `image` (the saved JPEG path from EvidenceReference).
Keep the reporting directory and its `evidence_uav` images together when submitting.
Reports are emitted on receipt at the GCS, or at shutdown if undelivered; their timestamp
is the original claim time. When relayed, `vehicles` lists the source and relay manifest
names in order. Synthetic negative marker IDs identify object-only claims, not ArUco IDs.
`comms` records map each completed PacketHop to `from`, `to`, `type`, `summary`, and
`vehicle` (the sending drone, or the receiving drone for GCS acknowledgements).

End the official run with `uavsim down` and submit its generated `.tar.gz` unmodified
beside this separate log and evidence directory. This offline integration does not run
UAVSim or produce that archive.
