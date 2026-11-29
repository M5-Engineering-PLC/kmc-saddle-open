#!/bin/sh
# Build and run the host tests of the firmware core. Needs g++ (C++17).
set -e
cd "$(dirname "$0")"
SRC=../kmc_saddle/src
g++ -std=c++17 -O1 -Wall -Wextra -o test_fw test_fw.cpp $SRC/fw.cpp $SRC/dsp.cpp $SRC/drivers.cpp
./test_fw
