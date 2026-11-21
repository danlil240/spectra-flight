#!/bin/sh
# Gate a pipeline on a flight log: analyze it against checks.yaml and pass the exit code on.
#
#   check_log.sh FLIGHT.ulg [RESULTS_DIR]
#
# Exit codes, from spectra-flight: 0 no failing check; 1 at least one check of level fail does
# not hold; 2 the log or the check file cannot be used; 3 an internal error.
set -u
log=${1:?usage: check_log.sh FLIGHT.ulg [RESULTS_DIR]}
out=${2:-$(dirname "$log")}
here=$(dirname "$0")

spectra-flight analyze "$log" --checks "$here/checks.yaml" --out "$out"
