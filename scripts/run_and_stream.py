#!/usr/bin/env python3
"""
Live Terminal Output Runner.
Runs a command and streams raw stdout and stderr in real time directly to:
1. /home/azureuser/uavx-project/logs/live_terminal_output.txt (raw text)
2. /home/azureuser/uavx-project/logs/live_terminal_output.md (fenced markdown block)
"""

import sys
import subprocess
import time
from pathlib import Path

LOG_TXT = Path("/home/azureuser/uavx-project/logs/live_terminal_output.txt")
LOG_MD = Path("/home/azureuser/uavx-project/logs/live_terminal_output.md")

def stream_command(cmd: str):
    header = f"=== UAV-X LIVE EXECUTION: {cmd} ===\nStarted: {time.strftime('%Y-%m-%d %H:%M:%S UTC', time.gmtime())}\n\n"
    print(header, end="")
    LOG_TXT.parent.mkdir(parents=True, exist_ok=True)
    LOG_TXT.write_text(header)
    
    with open(LOG_TXT, "a", buffering=1) as f_txt:
        p = subprocess.Popen(
            cmd,
            shell=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1,
            executable="/bin/bash"
        )
        
        lines = [header]
        for line in p.stdout:
            sys.stdout.write(line)
            sys.stdout.flush()
            f_txt.write(line)
            f_txt.flush()
            lines.append(line)
            # Update markdown live every few lines
            if len(lines) % 5 == 0 or "PASS" in line or "FAIL" in line or "STEP" in line:
                md_content = f"# UAV-X Live Terminal Output\n\n**Command:** `{cmd}`  \n**Status:** Running...\n\n```text\n{''.join(lines[-150:])}\n```\n"
                LOG_MD.write_text(md_content)

        p.wait()
        footer = f"\n=== Process Exited with Code {p.returncode} at {time.strftime('%Y-%m-%d %H:%M:%S UTC', time.gmtime())} ===\n"
        print(footer, end="")
        f_txt.write(footer)
        f_txt.flush()
        lines.append(footer)
        
        status_str = "SUCCESS" if p.returncode == 0 else f"FAILED (Code {p.returncode})"
        md_content = f"# UAV-X Live Terminal Output\n\n**Command:** `{cmd}`  \n**Status:** {status_str}\n\n```text\n{''.join(lines[-200:])}\n```\n"
        LOG_MD.write_text(md_content)
        
        return p.returncode

if __name__ == "__main__":
    if len(sys.argv) < 2:
        print("Usage: run_and_stream.py <command>")
        sys.exit(1)
    full_cmd = " ".join(sys.argv[1:])
    rc = stream_command(full_cmd)
    sys.exit(rc)
