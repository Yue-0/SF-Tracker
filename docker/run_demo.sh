#!/usr/bin/env bash
# Usage: see the header of the Dockerfile.
workspace=/ws
if [ "${TIMING:-0}" = "1" ]; then workspace=/ws_timing; fi
if [ "${FIXED:-0}" = "1" ]; then workspace=/ws_fixed; fi
if [ "${FIXED:-0}" = "2" ]; then workspace=/ws_units; fi
. "$workspace/devel/setup.bash"
# no exec: as process 1 of the container xvfb-run would wait for ever for the signal of Xvfb
xvfb-run -a -s "-screen 0 1024x768x24" python3 /demo/run_demo.py
