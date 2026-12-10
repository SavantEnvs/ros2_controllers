#!/usr/bin/env bash
# mayhem/build.sh: builds joint_trajectory_controller, diff_drive_controller and pid_controller (sanitized, DWARF 3), the fuzz harnesses
# (libFuzzer + standalone), and the controller's own gmock tests (normal flags) for test.sh.
# Every dependency is a ROS rolling apt package baked into the image (/opt/ros/rolling): no network.
set -euo pipefail
[ -n "${SOURCE_DATE_EPOCH:-}" ] || unset SOURCE_DATE_EPOCH
: "${SANITIZER_FLAGS=-fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer}"
: "${DEBUG_FLAGS:=-g -gdwarf-3}"
: "${CC:=clang}" ; : "${CXX:=clang++}" ; : "${LIB_FUZZING_ENGINE:=-fsanitize=fuzzer}"
: "${MAYHEM_JOBS:=$(nproc)}"
: "${COVERAGE_FLAGS=}"
: "${SRC:=/mayhem}"
export CC CXX
cd "$SRC"
B="$SRC/mayhem/build"          # gitignored by mayhem/.gitignore
ROS=/opt/ros/rolling
FUZZ_CFLAGS="-O1 $SANITIZER_FLAGS $DEBUG_FLAGS"
[ -n "$SANITIZER_FLAGS" ] && FUZZ_CFLAGS="$FUZZ_CFLAGS -fsanitize=fuzzer-no-link"

# 1) the controllers, instrumented (CMAKE_BUILD_TYPE None: only our flags, so -gdwarf-3 holds)
for pkg in joint_trajectory_controller diff_drive_controller pid_controller; do
  cmake -S "$pkg" -B "$B/fuzz-$pkg" -DCMAKE_PREFIX_PATH="$ROS" \
    -DCMAKE_BUILD_TYPE=None -DBUILD_TESTING=OFF -DCMAKE_INSTALL_PREFIX="$B/install-fuzz" \
    -DCMAKE_C_FLAGS="$FUZZ_CFLAGS" -DCMAKE_CXX_FLAGS="$FUZZ_CFLAGS"
  cmake --build "$B/fuzz-$pkg" -j"$MAYHEM_JOBS"
  cmake --install "$B/fuzz-$pkg" >/dev/null
done

# 2) the harnesses (fuzzer + standalone reproducer), each linked with mayhem/lsan_off.cc
cmake -S mayhem/harnesses -B "$B/harnesses" -DCMAKE_PREFIX_PATH="$B/install-fuzz;$ROS" \
  -DCMAKE_BUILD_TYPE=None -DSTANDALONE_FUZZ_MAIN="$STANDALONE_FUZZ_MAIN" \
  -DLIB_FUZZING_ENGINE="$LIB_FUZZING_ENGINE" -DLSAN_OFF_SRC="$SRC/mayhem/lsan_off.cc" \
  -DCMAKE_C_FLAGS="$FUZZ_CFLAGS" -DCMAKE_CXX_FLAGS="$FUZZ_CFLAGS"
cmake --build "$B/harnesses" -j"$MAYHEM_JOBS"
mkdir -p "$B/bin"
for h in fuzz_trajectory fuzz_jtc_configure fuzz_jtc_topic fuzz_jtc_tolerances fuzz_diff_drive fuzz_pid_controller; do
  cp -f "$B/harnesses/$h" "$B/harnesses/$h-standalone" "$B/bin/"
done

# 3) upstream's unit tests for the Trajectory class and tolerances, normal flags (test.sh runs them)
cmake -S joint_trajectory_controller -B "$B/jtc-test" -DCMAKE_PREFIX_PATH="$ROS" \
  -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON \
  -DCMAKE_C_FLAGS="$COVERAGE_FLAGS" -DCMAKE_CXX_FLAGS="$COVERAGE_FLAGS"
cmake --build "$B/jtc-test" -j"$MAYHEM_JOBS" --target test_trajectory test_tolerances
