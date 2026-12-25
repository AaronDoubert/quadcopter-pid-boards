#!/bin/sh
# Tests the flight code on a PC. Needs g++.
cd "$(dirname "$0")" || exit 1
out=$(mktemp) && g++ -O2 -Wall -Wextra -Wno-misleading-indentation -Wno-format-extra-args -Wno-format-security -I../lib/flight test.cpp ../lib/flight/flight.cpp -o "$out" && "$out"; r=$?
rm -f "$out"; exit $r
