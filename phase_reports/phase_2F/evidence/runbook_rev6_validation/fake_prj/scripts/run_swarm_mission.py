# FAKE mission for local helper tests only: writes a liveness record with its pid, sleeps, default SIGINT handling.
import json, os, sys, time
d = sys.argv[sys.argv.index("--log-dir") + 1]; os.makedirs(d, exist_ok=True)
json.dump({"pid": int(os.environ.get("FAKE_LIVENESS_PID", os.getpid()))}, open(os.path.join(d, "mission_liveness.json"), "w"))
print("fake mission started", os.getpid(), flush=True)
time.sleep(30)
sys.exit(0)
