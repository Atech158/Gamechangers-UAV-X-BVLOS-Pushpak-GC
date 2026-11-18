#!/usr/bin/env python3
"""
Launcher script for UAV-X Live Visual Monitoring & Perception Dashboard.
Binds strictly to 127.0.0.1:8080 (zero public exposure).
Access via SSH Tunnel:
    ssh -N -L 8080:127.0.0.1:8080 azureuser@<VPS_IP>
Then navigate to http://localhost:8080 on your Mac browser.
"""

import os
import sys
from pathlib import Path

# Add src to python path
PROJ_ROOT = Path(__file__).resolve().parent.parent
SRC_DIR = PROJ_ROOT / "src"
if str(SRC_DIR) not in sys.path:
    sys.path.insert(0, str(SRC_DIR))

import uvicorn
from uavx.dashboard.backend import app, manager

def main():
    port = int(os.environ.get("UAVX_DASHBOARD_PORT", 8080))
    host = "127.0.0.1"

    print("=" * 80)
    print("      UAV-X LIVE VISUAL MONITORING & PERCEPTION DASHBOARD")
    print("=" * 80)
    print(f"Local Server URL : http://{host}:{port}")
    print(f"Camera Topic     : /ardupilot_iris_gimbal_0/gimbal_cam/image_raw")
    print(f"MAVLink Polling  : UDP 127.0.0.1:14750..14780 (extra_out)")
    print(f"Security Mode    : STRICT LOCALHOST BINDING (127.0.0.1)")
    print("-" * 80)
    print("MAC SSH TUNNEL COMMAND:")
    print(f"    ssh -N -L {port}:127.0.0.1:{port} azureuser@<YOUR_VPS_PUBLIC_IP>")
    print(f"Then open in Chrome/Safari: http://localhost:{port}")
    print("=" * 80)

    # Start background ROS 2 and MAVLink threads
    manager.start()

    # Run ASGI server
    uvicorn.run(app, host=host, port=port, log_level="info")

if __name__ == "__main__":
    main()
