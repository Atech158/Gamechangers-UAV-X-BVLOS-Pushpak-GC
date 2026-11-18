#!/usr/bin/env bash
# ==============================================================================
# UAV-X Master Deliverable Generator
# Compiles plots, evaluation reports, and cinematic 1080p flight video in one step
# ==============================================================================

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(dirname "$SCRIPT_DIR")"
cd "$PROJECT_ROOT"

# Activate Python environment
if [ -f "$PROJECT_ROOT/../uavx-env/bin/activate" ]; then
    source "$PROJECT_ROOT/../uavx-env/bin/activate"
elif [ -f "$HOME/uavx-env/bin/activate" ]; then
    source "$HOME/uavx-env/bin/activate"
fi

# Determine target run directory
RUN_TARGET="${1:-$(ls -td logs/runs/run_* 2>/dev/null | head -1)}"
WORLD="${2:-urban_canyon}"

if [ -z "$RUN_TARGET" ] || [ ! -d "$RUN_TARGET" ]; then
    echo "Error: No valid flight run directory found in logs/runs/."
    exit 1
fi

RUN_ID="$(basename "$RUN_TARGET")"

echo "=========================================================="
echo " [UAV-X] Compiling All Competition Deliverables"
echo " Run Target: $RUN_TARGET ($RUN_ID)"
echo " World:      $WORLD"
echo "=========================================================="

# 1. Generate 2D Trajectory & RF Link Quality Plots
echo ""
echo "[Step 1/3] Generating publication-grade trajectory & RF timeline plots..."
python tools/plot_mission_results.py "$RUN_TARGET" --world "$WORLD"

# 2. Compile Standalone EVALUATION_REPORT.md
echo ""
echo "[Step 2/3] Compiling competition deliverable EVALUATION_REPORT.md..."
python tools/generate_evaluation_report.py

# 3. Render Cinematic 1080p MP4 Video
echo ""
echo "[Step 3/3] Rendering 1080p cinematic swarm flight video..."
mkdir -p docs/videos
python tools/render_cinematic_mission.py "$RUN_TARGET" \
    --output "docs/videos/mission_${RUN_ID}_cinematic.mp4" \
    --world "$WORLD" \
    --fps 30

echo ""
echo "=========================================================="
echo "✓ ALL DELIVERABLES GENERATED SUCCESSFULLY!"
echo "----------------------------------------------------------"
echo " 1. 2D Trajectory Plot:     docs/images/trajectory_2d.png"
echo " 2. RF Quality Timeline:    docs/images/link_quality_timeline.png"
echo " 3. Final Evaluation Docs:  EVALUATION_REPORT.md"
echo " 4. 1080p Flight Video:     docs/videos/mission_${RUN_ID}_cinematic.mp4"
echo " 5. Telemetry & Logs:       $RUN_TARGET/"
echo "=========================================================="
