#!/bin/sh
# The SITL gate: fly PX4 SIH (or Gazebo's x500) headless in the PX4 development container with a
# parameter file applied, copy the log out and check it with spectra-flight against checks.yaml.
#
#   run_sitl.sh [PARAM_FILE] [OUT_DIR]
#
# PARAM_FILE  parameters to fly with, one "NAME VALUE" per line, # comments (default
#             params/stock.params beside this script). SDLOG_PROFILE 17 is always set.
# OUT_DIR     where flight.ulg, its results, px4.log and fly.log go
#             (default sitl-logs/<parameter file name>).
#
# Environment: SIM, the simulator: sih (the default, sihsim_quadx) or gz (Gazebo gz-garden,
# headless: gz_x500, airframe 4001; with a Gazebo EXPORT its model, gz_<name>, on airframe 4001).
# FLY_ARGS, arguments for fly.py (FLY_ARGS="--pattern drag" flies the drag
# pattern); FLY_TIMEOUT, the flight's time limit in s (default 900, 1800 when FLY_ARGS names
# the drag pattern); VEHICLE, a vehicle data file the analysis gets as --vehicle.
# EXPORT=DIR, an export for SIM's simulator (spectra-flight export --to sih, or --to gazebo under
# SIM=gz): its vehicle.params is applied after PARAM_FILE, and a Gazebo export's model/<name> is
# put on GZ_SIM_RESOURCE_PATH. PLAN=DIR, a replay plan for SIM's simulator (spectra-flight
# replay-plan --to sih, or --to gazebo under SIM=gz): its controller.params is applied last, fly.py flies its plan.json (--pattern replay; FLY_ARGS
# must be empty), FLY_TIMEOUT defaults to the plan's flight time plus 300 s, and the checks
# are not run (the comparison is spectra-flight compare's, by hand or by the caller). With
# EXPORT or PLAN the merged parameters, a later file winning, are written to
# OUT_DIR/applied.params, applied and checked against the log.
#
# Exit code: spectra-flight's: 0 no check of level fail broken (with PLAN: the replay was
# flown with its parameters); 1 at least one is; 2 the log, the check file, the parameter
# file, the export or the plan cannot be used (also: they were written for another simulator than
# SIM's, a Gazebo plan without EXPORT allocates to other than the stock x500's 4 rotors, or the
# log does not hold the file's parameters, so PX4 did not take one); 3 an internal error in
# spectra-flight.
# 4: the simulation or the flight failed, so there is no log to check.
#
# The first run clones PX4 and builds px4_sitl into the Docker volume $PX4_VOLUME (about
# 10 to 30 minutes); later runs reuse it. Needs docker and spectra-flight on the PATH, or
# SPECTRA_FLIGHT set to the command, and a Python with pyulog (spectra-flight's) as python3 or
# python on the PATH, or PYTHON set to it. Works from Linux, WSL and Git Bash on Windows.
set -u

here=$(dirname "$0")
params=${1:-$here/params/stock.params}
name=$(basename "$params" .params)
out=${2:-sitl-logs/$name}

PX4_TAG=${PX4_TAG:-v1.15.4}
PX4_IMAGE=${PX4_IMAGE:-px4io/px4-dev-simulation-jammy@sha256:ba6f790b63f8fec427aaf174a7cb6a89950c69083653e7f67543f49b9ce20928}
PX4_VOLUME=${PX4_VOLUME:-spectra-flight-px4-$PX4_TAG}
SPECTRA_FLIGHT=${SPECTRA_FLIGHT:-spectra-flight}
FLY_ARGS=${FLY_ARGS:-}
SIM=${SIM:-sih}
EXPORT=${EXPORT:-}
PLAN=${PLAN:-}
VEHICLE=${VEHICLE:-}
PX4=/work/PX4-Autopilot
ROOTFS=$PX4/build/px4_sitl_default/rootfs

# Paths inside the container must reach docker unchanged (Git Bash rewrites /paths otherwise).
dk() { env MSYS_NO_PATHCONV=1 docker "$@"; }
say() { echo "[run_sitl] $*"; }

# The target an export or a plan names for each simulator.
case "$SIM" in
    sih) want=sih ;;
    gz) want=gazebo ;;
    *) say "SIM=$SIM: the simulator is sih or gz"; exit 2 ;;
esac
if [ ! -f "$params" ]; then
    say "no parameter file: $params"
    exit 2
fi
if [ -n "$VEHICLE" ] && [ ! -f "$VEHICLE" ]; then
    say "no vehicle file: $VEHICLE"
    exit 2
fi
# The Python that reads the log's parameters back after the flight (check_params.py).
if [ -z "${PYTHON:-}" ]; then
    for p in python3 python; do
        if "$p" -c "import pyulog" >/dev/null 2>&1; then PYTHON=$p; break; fi
    done
fi
if [ -z "${PYTHON:-}" ] || ! "$PYTHON" -c "import pyulog" >/dev/null 2>&1; then
    say "no Python with pyulog: set PYTHON to the one spectra-flight is installed in"
    exit 2
fi
gz_model=x500  # PX4's own; a Gazebo export brings its own
if [ -n "$EXPORT" ]; then
    if [ ! -f "$EXPORT/vehicle.params" ]; then
        say "no vehicle.params in EXPORT=$EXPORT"
        exit 2
    fi
    target=$("$PYTHON" "$here/replay_lib.py" export-target "$EXPORT") || exit 2
    if [ "$target" != "$want" ]; then
        say "the export in $EXPORT is for $target; SIM=$SIM flies $want exports" \
            "(export --to $want, or the SIM that flies $target)"
        exit 2
    fi
    if [ "$SIM" = gz ]; then
        gz_model=$("$PYTHON" "$here/replay_lib.py" export-model "$EXPORT") || exit 2
        case "$gz_model" in
            *[!a-z0-9_]*) say "the model name $gz_model in $EXPORT/model is not a-z, 0-9, _"
                          exit 2 ;;
        esac
    fi
fi
if [ -n "$PLAN" ]; then
    if [ ! -f "$PLAN/plan.json" ] || [ ! -f "$PLAN/controller.params" ]; then
        say "no plan.json and controller.params in PLAN=$PLAN"
        exit 2
    fi
    if [ -n "$FLY_ARGS" ]; then
        say "PLAN flies the replay pattern: FLY_ARGS must be empty (it is \"$FLY_ARGS\")"
        exit 2
    fi
    # Reads and checks the plan, which must be for SIM's simulator.
    target=$("$PYTHON" "$here/replay_lib.py" target "$PLAN/plan.json") || exit 2
    if [ "$target" != "$want" ]; then
        say "the plan in $PLAN is for $target; SIM=$SIM flies $want plans" \
            "(replay-plan --to $want, or the SIM that flies $target)"
        exit 2
    fi
    # A Gazebo plan allocates to the log's rotors in the log's order; without an export of the
    # log's vehicle it flies on the stock x500, which has four motors in its own order.
    if [ "$SIM" = gz ] && [ -z "$EXPORT" ]; then
        rotors=$("$PYTHON" "$here/replay_lib.py" rotor-count "$PLAN/controller.params") || exit 2
        if [ "$rotors" != 4 ]; then
            say "the plan in $PLAN allocates to $rotors rotors (CA_ROTOR_COUNT); the stock x500" \
                "has 4: fly it with EXPORT, a Gazebo export of the log's vehicle"
            exit 2
        fi
    fi
    flight_s=$("$PYTHON" "$here/replay_lib.py" flight-time "$PLAN/plan.json") || exit 2
    FLY_TIMEOUT=${FLY_TIMEOUT:-$((flight_s + 300))}
    FLY_ARGS="--pattern replay --plan /tmp/sitl/plan.json"
fi
case "$FLY_ARGS" in
    *drag*) FLY_TIMEOUT=${FLY_TIMEOUT:-1800} ;;  # about 14.5 minutes of flight
    *) FLY_TIMEOUT=${FLY_TIMEOUT:-900} ;;
esac
# With an export or a plan, the parameters flown are the files merged, a later one winning.
if [ -n "$EXPORT$PLAN" ]; then
    mkdir -p "$out" || exit 2
    set -- "$params"
    [ -n "$EXPORT" ] && set -- "$@" "$EXPORT/vehicle.params"
    [ -n "$PLAN" ] && set -- "$@" "$PLAN/controller.params"
    "$PYTHON" "$here/replay_lib.py" merge "$@" > "$out/applied.params" || {
        say "cannot merge $*"; exit 2; }
    say "parameters: $* -> $out/applied.params"
    params=$out/applied.params
fi
# "NAME VALUE" lines to PX4 shell commands, applied at boot before the modules and the logger
# start (rcS sources the first px4-rc.params on the PATH). A CR (a CRLF checkout) is dropped,
# and the value must be a number: PX4 would take "0.32<CR>" or a typo without stopping.
rc_params=$(sed 's/#.*//' "$params" | awk '
    { sub(/\r$/, "") }
    NF == 0 { next }
    NF != 2 || $1 !~ /^[A-Z][A-Z0-9_]*$/ ||
    $2 !~ /^[-+]?([0-9]+[.]?[0-9]*|[.][0-9]+)([eE][-+]?[0-9]+)?$/ {
        print "bad line: " $0 > "/dev/stderr"; bad = 1; next }
    { print "param set " $1 " " $2 }
    END { exit bad }') || { say "cannot use $params"; exit 2; }
mkdir -p "$out" || exit 2

say "PX4 $PX4_TAG in $PX4_IMAGE, build volume $PX4_VOLUME"
cid=$(dk run -d --rm -v "$PX4_VOLUME:/work" "$PX4_IMAGE" sleep infinity) || exit 4
trap 'dk rm -f "$cid" >/dev/null 2>&1' EXIT INT TERM

dk exec -i "$cid" sh -c 'mkdir -p /tmp/sitl/path && cat > /tmp/sitl/fly.py' < "$here/fly.py" &&
dk exec -i "$cid" sh -c 'cat > /tmp/sitl/requirements.txt' < "$here/requirements.txt" &&
if [ -n "$PLAN" ]; then
    dk exec -i "$cid" sh -c 'cat > /tmp/sitl/replay_lib.py' < "$here/replay_lib.py" &&
    dk exec -i "$cid" sh -c 'cat > /tmp/sitl/plan.json' < "$PLAN/plan.json"
fi &&
if [ "$SIM" = gz ] && [ -n "$EXPORT" ]; then
    dk exec "$cid" mkdir -p /tmp/sitl/models &&
    tar -C "$EXPORT/model" -cf - "$gz_model" | dk exec -i "$cid" tar -C /tmp/sitl/models -xf -
fi &&
printf 'param set SDLOG_PROFILE 17\n%s\n' "$rc_params" |
    dk exec -i "$cid" sh -c 'cat > /tmp/sitl/path/px4-rc.params' || exit 4

say "building px4_sitl and installing MAVSDK, once per volume"
dk exec -e PX4_TAG="$PX4_TAG" "$cid" sh -ec '
    if [ ! -f /work/.built-$PX4_TAG ]; then
        rm -rf /work/PX4-Autopilot
        git clone --depth 1 --branch $PX4_TAG \
            https://github.com/PX4/PX4-Autopilot.git /work/PX4-Autopilot
        # Only the submodules px4_sitl uses, shallow (the build would fetch them whole).
        git -C /work/PX4-Autopilot submodule update --init --recursive --depth 1 --jobs 8 -- \
            src/modules/mavlink/mavlink src/lib/events/libevents src/lib/heatshrink/heatshrink \
            src/drivers/gps/devices src/modules/uxrce_dds_client/Micro-XRCE-DDS-Client \
            Tools/simulation/gz Tools/simulation/jmavsim/jMAVSim \
            Tools/simulation/jsbsim/jsbsim_bridge
        make -C /work/PX4-Autopilot px4_sitl
        touch /work/.built-$PX4_TAG
    fi
    if ! cmp -s /tmp/sitl/requirements.txt /work/python/requirements.txt; then
        rm -rf /work/python
        pip3 install -q --disable-pip-version-check --root-user-action=ignore \
            --target /work/python -r /tmp/sitl/requirements.txt
        cp /tmp/sitl/requirements.txt /work/python/
    fi' || { say "build failed"; exit 4; }

dk exec "$cid" sh -c "rm -rf $ROOTFS/log $ROOTFS/parameters*.bson $ROOTFS/dataman" || exit 4
# The PX4 shell needs a stdin that stays open (it spins on end of file).
if [ "$SIM" = gz ]; then
    # What "make px4_sitl gz_x500" runs, with the airframe named (4001, the x500's), so that a
    # model without an airframe of its own flies on it. PX4 sources gz_env.sh, which appends its
    # own models to GZ_SIM_RESOURCE_PATH, and starts "gz sim -s" (no GUI under HEADLESS); the
    # bridge spawns <model>/model.sdf from the resource path.
    say "starting PX4 Gazebo (gz_$gz_model, airframe 4001, headless) with $params"
    dk exec -d -e HEADLESS=1 -e PX4_SYS_AUTOSTART=4001 -e PX4_SIM_MODEL="gz_$gz_model" \
        ${EXPORT:+-e GZ_SIM_RESOURCE_PATH=/tmp/sitl/models} -w "$ROOTFS" "$cid" sh -c \
        'tail -f /dev/null | PATH=/tmp/sitl/path:$PATH ../bin/px4 > /tmp/sitl/px4.out 2>&1' ||
        exit 4
else
    say "starting PX4 SIH (sihsim_quadx) with $params"
    dk exec -d -e HEADLESS=1 -w "$PX4" "$cid" sh -c \
        'tail -f /dev/null | PATH=/tmp/sitl/path:$PATH make px4_sitl sihsim_quadx \
            > /tmp/sitl/px4.out 2>&1' || exit 4
fi

say "flying${FLY_ARGS:+ ($FLY_ARGS)}"
# FLY_ARGS is split into words on purpose.
# shellcheck disable=SC2086
dk exec -e PYTHONPATH=/work/python "$cid" \
    timeout "$FLY_TIMEOUT" python3 -u -W ignore::FutureWarning /tmp/sitl/fly.py $FLY_ARGS \
    > "$out/fly.log" 2>&1
fly_rc=$?
cat "$out/fly.log"
sleep 3  # the logger closes the file at disarm
dk exec "$cid" cat /tmp/sitl/px4.out > "$out/px4.log" 2>/dev/null
if [ "$fly_rc" -ne 0 ]; then
    say "the flight failed (fly.py exit $fly_rc); see $out/px4.log"
    exit 4
fi

ulg=$(dk exec "$cid" sh -c "ls -t $ROOTFS/log/*/*.ulg 2>/dev/null | head -n 1")
if [ -z "$ulg" ]; then
    say "PX4 wrote no log; see $out/px4.log"
    exit 4
fi
dk exec "$cid" cat "$ulg" > "$out/flight.ulg" || exit 4
say "log $ulg -> $out/flight.ulg"
dk rm -f "$cid" >/dev/null 2>&1

# PX4 reports a parameter it does not know on its console and boots on, so a file that did not
# apply would fly (and pass) stock parameters: the log must hold every value of the file.
if ! "$PYTHON" "$here/check_params.py" "$params" "$out/flight.ulg"; then
    say "the log does not hold the parameters of $params; see $out/px4.log"
    exit 2
fi

if [ -n "$PLAN" ]; then
    say "replay of $PLAN flown (see $out/fly.log); compare it with spectra-flight compare"
    exit 0
fi

if [ -n "$VEHICLE" ]; then
    $SPECTRA_FLIGHT analyze "$out/flight.ulg" --checks "$here/checks.yaml" --out "$out" \
        --vehicle "$VEHICLE"
else
    $SPECTRA_FLIGHT analyze "$out/flight.ulg" --checks "$here/checks.yaml" --out "$out"
fi
rc=$?
say "spectra-flight exit $rc"
exit $rc
