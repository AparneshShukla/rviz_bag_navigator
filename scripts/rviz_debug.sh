#!/usr/bin/env bash
# Run RViz2 with debug logging and record everything for later diagnosis.
#
#   scripts/rviz_debug.sh [--full] [--gdb] [rviz2 args...]
#
#   --full   debug level for EVERY logger (rcl, rmw, DDS...: very noisy).
#            Default: debug for rviz2 / rviz_common / rviz_default_plugins /
#            rviz_rendering / rviz_bag_navigator, info for the rest.
#   --gdb    run under gdb; on a crash the backtrace of all threads is logged.
#
# Each run writes ~/.ros/bagnav_debug/<date_time>/
#   full.log    every line RViz, the panel, Qt and the bag player print, timestamped
#   issues.log  only warnings, errors, crashes and other abnormal lines
#   env.txt     ROS / system info for the session
# and points ~/.ros/bagnav_debug/latest at it.


FULL=0
GDB=0
ARGS=()
for a in "$@"; do
  case "$a" in
    --full) FULL=1 ;;
    --gdb) GDB=1 ;;
    *) ARGS+=("$a") ;;
  esac
done

# Source ROS + this workspace unless already done.
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
if ! command -v rviz2 >/dev/null 2>&1; then
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash
fi
if [ -f "$WS/install/setup.bash" ]; then
  # shellcheck disable=SC1091
  source "$WS/install/setup.bash"
fi

ROOT="$HOME/.ros/bagnav_debug"
DIR="$ROOT/$(date +%Y-%m-%d_%H-%M-%S)"
mkdir -p "$DIR"
ln -sfn "$DIR" "$ROOT/latest"
FULL_LOG="$DIR/full.log"
ISSUES_LOG="$DIR/issues.log"

# Log format: severity, wall time, logger, message, source location. Unbuffered, no colour.
export RCUTILS_CONSOLE_OUTPUT_FORMAT='[{severity}] [{time}] [{name}]: {message} ({function_name}() {file_name}:{line_number})'
export RCUTILS_COLORIZED_OUTPUT=0
export RCUTILS_LOGGING_BUFFERED_STREAM=0
export PYTHONUNBUFFERED=1
# Tag Qt's own messages (qWarning etc.) so they can be told apart.
export QT_MESSAGE_PATTERN='[QT-%{type}] %{message} (%{function} %{file}:%{line})'

if [ "$FULL" = 1 ]; then
  LEVELS=(--log-level debug)
else
  LEVELS=(--log-level info)
  for l in rviz2 rviz_common rviz_default_plugins rviz_rendering rviz_bag_navigator; do
    LEVELS+=(--log-level "$l:=debug")
  done
fi

CMD=(rviz2 "${ARGS[@]}" --ros-args "${LEVELS[@]}")
GDB_CRASH=99
if [ "$GDB" = 1 ]; then
  # Pass Ctrl+C etc. straight to RViz; stop only on a real fault and dump every thread.
  cat > "$DIR/gdb_cmds" <<EOF
set pagination off
set print thread-events off
handle SIGINT nostop noprint pass
handle SIGTERM nostop noprint pass
handle SIGPIPE nostop noprint pass
handle SIGUSR1 nostop noprint pass
run
if \$_isvoid(\$_exitcode)
  echo \n=== CRASH BACKTRACE (crashing thread) ===\n
  bt
  echo \n=== ALL THREADS ===\n
  thread apply all bt
  quit $GDB_CRASH
else
  quit \$_exitcode
end
EOF
  CMD=(gdb -q -batch -x "$DIR/gdb_cmds" --args "${CMD[@]}")
fi

{
  echo "session:   $DIR"
  echo "started:   $(date --iso-8601=seconds)"
  echo "command:   ${CMD[*]}"
  echo "ROS:       ${ROS_DISTRO:-?}  RMW=${RMW_IMPLEMENTATION:-default}  DOMAIN=${ROS_DOMAIN_ID:-0}"
  echo "workspace: $WS"
  echo "panel pkg: $(ros2 pkg prefix rviz_bag_navigator 2>/dev/null || echo NOT FOUND)"
  echo "plugin .so built: $(stat -c %y "$WS"/install/rviz_bag_navigator/lib/librviz_bag_navigator*.so 2>/dev/null | head -1)"
  echo "kernel:    $(uname -r)"
  echo "GPU:       $(glxinfo -B 2>/dev/null | grep -E 'OpenGL renderer' || echo '?')"
  echo "free disk in ~/.ros: $(df -h "$HOME/.ros" | awk 'NR==2{print $4}')"
} > "$DIR/env.txt"

echo "[rviz_debug] logging to $DIR  (latest -> $ROOT/latest)"

# Timestamp every line (the bag player and Qt print without one), save it all,
# and copy abnormal lines into issues.log. Lines also still show in the terminal.
FILTER='
import sys, re, datetime, signal, collections
# Ctrl+C reaches the whole pipeline: keep logging until RViz itself has gone.
signal.signal(signal.SIGINT, signal.SIG_IGN)
signal.signal(signal.SIGTERM, signal.SIG_IGN)
sys.stdin.reconfigure(errors="replace")

# Always an issue, whatever the severity.
crash = re.compile(r"segmentation|core dumped|terminate called|what\(\)|traceback|"
                   r"received signal sig(?!int|pipe|term)|crash backtrace|\bsig(segv|abrt|bus|fpe|ill)\b|"
                   r"double free|corrupted|stack smashing|assert", re.I)
# Lines RViz/the panel log at a given severity: WARN and above, plus Qt warnings.
sev = re.compile(r"^\[(DEBUG|INFO|WARN|ERROR|FATAL)\]")
qt = re.compile(r"^\[QT-(\w+)\]")
# Lines without a severity (bag player, Ogre, gdb): judged by their words.
words = re.compile(r"\bfail|\berror|exception|cannot|could not|couldn.t|unable to|timed?\s?out|"
                   r"no such|not found|invalid|refused|dropp|discard|overflow|killed|"
                   r"\bwarn|abort|deadlock", re.I)
norm = re.compile(r"\[\d+\.\d+\]|0x[0-9a-f]+|\d+")
MAX_REPEAT = 3  # after this many copies of the same message, only count it

full = open(sys.argv[1], "a", buffering=1)
iss = open(sys.argv[2], "a", buffering=1)
seen = collections.Counter()
in_bt = False
for line in iter(sys.stdin.readline, ""):
    t = datetime.datetime.now().strftime("%H:%M:%S.%f")[:-3]
    out = f"{t} {line}"
    try:
        sys.stdout.write(line); sys.stdout.flush()
    except OSError:
        pass
    full.write(out)

    if crash.search(line):
        in_bt = in_bt or "CRASH BACKTRACE" in line
        iss.write(out); continue
    if in_bt:  # every line of the backtrace
        iss.write(out); continue
    m = sev.match(line)
    q = qt.match(line)
    if m:
        bad = m.group(1) in ("WARN", "ERROR", "FATAL")
    elif q:
        bad = q.group(1) in ("warning", "critical", "fatal")
    else:
        bad = bool(words.search(line))
    if not bad:
        continue
    key = norm.sub("#", line.strip())
    seen[key] += 1
    if seen[key] <= MAX_REPEAT:
        iss.write(out)
    elif seen[key] == MAX_REPEAT + 1:
        iss.write(f"{t} [rviz_debug] (repeating; further copies of the line above are counted at the end)\n")

rep = [(n, k) for k, n in seen.items() if n > MAX_REPEAT]
if rep:
    iss.write("\n=== REPEATED ISSUES (count, message pattern) ===\n")
    for n, k in sorted(rep, reverse=True):
        iss.write(f"{n:7d}x  {k[:300]}\n")
'

# Let Ctrl+C reach RViz but not end this script before the exit status is logged
# (a handler, not "ignore", so RViz itself still gets the default behaviour).
trap 'true' INT TERM
"${CMD[@]}" 2>&1 | python3 -u -c "$FILTER" "$FULL_LOG" "$ISSUES_LOG"
CODE=${PIPESTATUS[0]}

if [ "$GDB" = 1 ] && [ "$CODE" = "$GDB_CRASH" ]; then
  END="rviz2 CRASHED (backtrace above in the logs)"
elif [ "$CODE" -gt 128 ]; then
  END="rviz2 KILLED by signal $((CODE - 128)) ($(kill -l $((CODE - 128)) 2>/dev/null))"
else
  END="rviz2 exited with code $CODE"
fi
STAMP="$(date +%H:%M:%S.%3N) [rviz_debug] $END"
echo "$STAMP" | tee -a "$FULL_LOG" >> "$ISSUES_LOG"
echo "ended:     $(date --iso-8601=seconds)  ($END)" >> "$DIR/env.txt"
echo "[rviz_debug] $END. Logs: $DIR"
exit "$CODE"
