#!/bin/bash
# Start Webots unattended on one world, with an enforced wall-clock timeout.
# Usage: tools/run_webots.sh WORLD.wbt TIMEOUT_SECONDS LOG_PREFIX [DONE_FILE]
#   - Webots is started in the background; its PID is written to LOG_PREFIX.pid.
#   - The venv's bin/ is put first on PATH so the Webots "python3" command
#     (preference General.pythonCommand) resolves to the venv Python 3.11.
#   - Stops when: Webots exits by itself (e.g. supervisor simulationQuit), or
#     DONE_FILE appears, or TIMEOUT_SECONDS pass. Only the PID started here
#     (and its direct children) is ever signalled.
# Exit code: Webots' own exit code if it quit by itself; 124 on timeout;
#            0 if stopped because DONE_FILE appeared.
set -u
world="$1"; timeout_s="$2"; prefix="$3"; done_file="${4:-}"
project_dir="$(cd "$(dirname "$0")/.." && pwd)"
webots_home="${WEBOTS_HOME:-/Applications/Webots.app}"
mode="${WEBOTS_MODE:-fast}"
extra="${WEBOTS_EXTRA_FLAGS:---no-rendering --minimize}"

export WEBOTS_HOME="$webots_home"
# WEBOTS_USE_VENV_PATH=0 leaves PATH alone (used to test the runtime.ini mechanism on its own).
if [ "${WEBOTS_USE_VENV_PATH:-1}" = 1 ]; then
    export VIRTUAL_ENV="$project_dir/venv"
    export PATH="$project_dir/venv/bin:$PATH"
fi

start=$(date +%s)
# shellcheck disable=SC2086
"$webots_home/Contents/MacOS/webots" --batch --mode="$mode" $extra --stdout --stderr "$world" \
    > "$prefix.stdout.log" 2> "$prefix.stderr.log" &
pid=$!
echo "$pid" > "$prefix.pid"
echo "started webots pid=$pid mode=$mode extra='$extra' world=$world"

reason=timeout
while [ $(( $(date +%s) - start )) -lt "$timeout_s" ]; do
    if ! kill -0 "$pid" 2>/dev/null; then reason=exited; break; fi
    if [ -n "$done_file" ] && [ -e "$done_file" ]; then reason=done_file; break; fi
    sleep 1
done

rc=0
if [ "$reason" = exited ]; then
    wait "$pid"; rc=$?
else
    children=$(pgrep -P "$pid" | tr '\n' ' ')
    kill -TERM "$pid" 2>/dev/null
    for _ in 1 2 3 4 5 6 7 8 9 10; do kill -0 "$pid" 2>/dev/null || break; sleep 1; done
    if kill -0 "$pid" 2>/dev/null; then echo "SIGTERM ignored, sending SIGKILL to $pid"; kill -KILL "$pid"; fi
    wait "$pid" 2>/dev/null
    for c in $children; do
        if kill -0 "$c" 2>/dev/null; then echo "killing leftover child $c"; kill -TERM "$c"; fi
    done
    [ "$reason" = timeout ] && rc=124
fi
echo "stopped: reason=$reason rc=$rc wall_seconds=$(( $(date +%s) - start ))"
exit $rc
