#!/usr/bin/env bash
# Runs one test by its exact name and fails unless exactly that test ran and passed.
# A filter that matches no test is a broken gate, not a pass.
#
# Usage: bash ci/exact-test.sh <exact test name> <cargo test selector args...>
# Example: bash ci/exact-test.sh engine_is_bevy_free --test gate_engine_bevy_free
set -uo pipefail

usage="usage: exact-test.sh <exact test name> <cargo test selector args...>"
if [ "$#" -lt 1 ] || [ -z "$1" ]; then
    echo "GATE broken: missing test name; $usage" >&2
    exit 1
fi

name="$1"
shift

output="$(cargo test --locked "$@" -- --exact "$name" --format pretty --color never 2>&1)"
status=$?
printf '%s\n' "$output"

if [ "$status" -ne 0 ]; then
    echo "cargo test failed with exit code $status" >&2
    exit "$status"
fi

ok_lines="$(printf '%s\n' "$output" | grep -Fxc "test $name ... ok")"
if [ "$ok_lines" -ne 1 ] || ! printf '%s\n' "$output" | grep -Eq '^test result: ok\. 1 passed; 0 failed;'; then
    echo "GATE broken: filter '$name' matched no test" >&2
    exit 1
fi
