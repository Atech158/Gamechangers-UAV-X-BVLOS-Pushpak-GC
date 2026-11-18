#!/usr/bin/env python3
"""
Patches meity_grand_challenge/start_container.sh to add a Docker bind mount
for /home/azureuser/uavx-project -> /workspace/uavx-project.
"""

from pathlib import Path

target_file = Path("/home/azureuser/meity_grand_challenge/start_container.sh")
if not target_file.exists():
    print(f"Error: {target_file} does not exist.")
    exit(1)

content = target_file.read_text(encoding="utf-8")

old_target = '-v "${WORKSPACE_DIR}:/workspace" \\'
new_replacement = '-v "${WORKSPACE_DIR}:/workspace" \\\n        -v "/home/azureuser/uavx-project:/workspace/uavx-project" \\'

if '/workspace/uavx-project' in content:
    print("start_container.sh already contains uavx-project bind mount.")
elif old_target in content:
    updated = content.replace(old_target, new_replacement, 1)
    target_file.write_text(updated, encoding="utf-8")
    print("Successfully patched start_container.sh with uavx-project bind mount.")
else:
    print("Warning: old target string not found in start_container.sh")
