#!/usr/bin/env bash
# Starts the AutoNav simulation inside this laptop's 5.7 GB RAM budget.
#
#     bash scripts/run_sim.sh            # headless Gazebo + RViz  (~1.5 GB, the default)
#     bash scripts/run_sim.sh --gui      # add the Gazebo 3D window (~3.2 GB, close your editor first)
#     bash scripts/run_sim.sh --no-rviz  # no visualiser at all     (~0.9 GB, for tests)
#
# Why not just `ros2 launch autonav_description sim.launch.py`? That brings up the
# Gazebo GUI, which on this machine overcommits memory, thrashes swap until the
# desktop freezes, and ends with the kernel OOM-killing VS Code. This wrapper
# refuses to start when RAM is short, and marks the simulation as the kernel's
# first OOM victim so your editor survives instead.
set -euo pipefail

cd "$(dirname "$0")/.."

gui=false
rviz=true
extra_args=()
for arg in "$@"; do
  case "$arg" in
    --gui)     gui=true ;;
    --no-rviz) rviz=false ;;
    -h|--help) sed -n '2,12p' "$0" | sed 's/^# \?//'; exit 0 ;;
    *)         extra_args+=("$arg") ;;   # passed through, e.g. x:=2.0 yaw:=1.57
  esac
done

# --- Preflight: is there enough free RAM to survive the launch? ---------------
avail_mb=$(awk '/^MemAvailable:/ {print int($2/1024)}' /proc/meminfo)
swap_used_mb=$(awk '/^SwapTotal:/{t=$2} /^SwapFree:/{f=$2} END {print int((t-f)/1024)}' /proc/meminfo)

if $gui; then
  need_mb=3200; mode="Gazebo GUI + RViz"
elif $rviz; then
  need_mb=1600; mode="headless Gazebo + RViz"
else
  need_mb=900;  mode="headless Gazebo, no visualiser"
fi

printf 'Mode:      %s\nNeeds:     ~%d MB\nAvailable: %d MB (%d MB already in swap)\n\n' \
  "$mode" "$need_mb" "$avail_mb" "$swap_used_mb"

if (( avail_mb < need_mb )); then
  echo "Not enough free RAM. Close some of these first:" >&2
  ps -eo rss,args --sort=-rss | awk 'NR>1 && $1>120000 {printf "  %5.0f MB  %s\n", $1/1024, substr($0, index($0,$2), 70)}' | head -8 >&2
  cat >&2 <<'EOF'

Biggest wins on this laptop:
  - Close VS Code              (~1.4 GB across its 14 processes)
  - Close Chrome               (~1.1 GB across its 12 processes)
  - sudo systemctl stop docker mysql mongod   (idle services you are not using)

Or run a lighter mode:  bash scripts/run_sim.sh --no-rviz
EOF
  exit 1
fi

# --- Make the simulation, not your editor, the kernel's first OOM victim ------
# Raising oom_score_adj never needs root, and children inherit the value, so every
# Gazebo/RViz/bridge process below becomes a far more attractive target than VS Code.
echo 1000 > /proc/self/oom_score_adj 2>/dev/null \
  || echo "warning: could not set oom_score_adj; the OOM killer may pick VS Code" >&2

# --- Launch, then guarantee nothing survives ----------------------------------
# `ros2 launch` alone is not enough to clean up. It signals the `ruby` wrapper that
# starts Gazebo, but the real `gz sim` process survives its parent's death and keeps
# holding a gigabyte. Leaking one per run is how this laptop ends up swapping.
#
# So: `set -m` puts the launch in its own process group, and teardown signals the whole
# group with escalation. The wrapper stays in the terminal's session, so Ctrl-C and a
# closed terminal both still reach it.
launch_args=(headless:=true rviz:="$rviz")
$gui && launch_args=(headless:=false rviz:="$rviz")

echo "Starting the simulation. Press Ctrl-C to stop everything."
set -m
ros2 launch autonav_description sim.launch.py "${launch_args[@]}" "${extra_args[@]}" &
launch_pid=$!
set +m

# Wait for every process in the group to go away, up to $1 tenths of a second.
# `kill -0` on a negative pid succeeds while any member of the group is alive.
await_group_exit() {
  local tries=$1
  while (( tries-- > 0 )); do
    kill -0 "-$launch_pid" 2>/dev/null || return 0
    sleep 0.1
  done
  return 1
}

shutdown() {
  trap - INT TERM EXIT        # a second Ctrl-C must not re-enter this
  echo
  echo "Shutting the simulation down..."
  kill -INT "-$launch_pid" 2>/dev/null
  await_group_exit 150 && { echo "Stopped cleanly."; return; }

  echo "Still running after 15 s; sending SIGTERM."
  kill -TERM "-$launch_pid" 2>/dev/null
  await_group_exit 50 && { echo "Stopped."; return; }

  # Whatever is left is ignoring polite signals -- almost always gz sim itself.
  echo "Force-killing the remaining simulation processes."
  kill -KILL "-$launch_pid" 2>/dev/null
  await_group_exit 30 || echo "warning: something in the group would not die" >&2
}
trap shutdown INT TERM EXIT

# Runs on a normal exit too: when ros2 launch returns on its own, the trap still fires
# and reaps the Gazebo process it left behind.
wait "$launch_pid"
