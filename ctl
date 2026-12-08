#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")"
export ROBOSIMSTUDIO_RENDERER="${ROBOSIMSTUDIO_RENDERER:-tiled}"
export PYTHONPATH="$PWD${PYTHONPATH:+:$PYTHONPATH}"
exec "${PYTHON:-$PWD/.venv/bin/python}" -m robosimstudio_real2sim_agent --run-dir "$PWD/run" "$@"
