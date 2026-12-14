#!/usr/bin/env bash
# ==============================================================================
# Script: start_pipe_sim.sh
# Purpose: Jalankan world inspeksi pipa bawah air (pipa_underwater.world)
#          dengan konfigurasi GUI bawah air worlds/pipa_gui.config.
#
# Pemakaian:
#   ./scripts/start_pipe_sim.sh              # Gazebo GUI + server
#   ./scripts/start_pipe_sim.sh --server     # server saja (headless sensor)
#   ./scripts/start_pipe_sim.sh --no-gui     # sama dengan --server
#
# World asli tidak diubah. Model baru: pipa, seabed_pipa, water_surface,
# bluerov2_heavy_pipe (lihat scripts/make_pipe_assets.py).
# ==============================================================================
set -euo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SERVER_ONLY=0
for arg in "$@"; do
    case "$arg" in
        --server|--no-gui) SERVER_ONLY=1 ;;
        -h|--help)
            awk 'NR>1 && /^#/ {sub(/^# ?/, ""); print; next} NR>1 {exit}' "${BASH_SOURCE[0]}"
            exit 0
            ;;
        *)
            echo "[ERROR] Argumen tidak dikenal: $arg" >&2
            exit 1
            ;;
    esac
done

RUNNING=$(pgrep -f '^gz sim' || true)
if [ -n "$RUNNING" ]; then
    echo "[ERROR] Sudah ada server Gazebo berjalan:" >&2
    ps -o pid,etime,args -p "$(echo "$RUNNING" | tr '\n' ',' | sed 's/,$//')" >&2
    echo "Bersihkan dulu: pkill -9 -f '^gz sim'" >&2
    exit 1
fi

export GZ_SIM_RESOURCE_PATH="$REPO_DIR/models:$REPO_DIR/worlds:${GZ_SIM_RESOURCE_PATH:-}"
export GZ_SIM_SYSTEM_PLUGIN_PATH="$HOME/ardupilot_gazebo/build:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"
WORLD_PATH="$REPO_DIR/worlds/pipa_underwater.world"

cd "$REPO_DIR"
if [ "$SERVER_ONLY" -eq 1 ]; then
    exec gz sim -v 3 -r -s "$WORLD_PATH"
fi
exec gz sim -v 3 -r --gui-config "$REPO_DIR/worlds/pipa_gui.config" "$WORLD_PATH"
