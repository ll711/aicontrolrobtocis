#!/bin/bash
# usage: build.sh <name> <extra -D flags...>
set -e
S=$HOME/mnt/aicontrolrobtocis/RoboticsScienceAndSystems-main; ST=$S/StampC3_Template
name=$1; shift; O=$HOME/work/pathfix/build/$name; mkdir -p $O
legacy=0; feas=1; for a in "$@"; do case $a in -DTREE2_USE_LEGACY=1) legacy=1;; -DTREE2_MOTOR_FEASIBILITY=0) feas=0;; esac; done
D="-DTREE2_USE_LEGACY=$legacy -DTREE2_MOTOR_FEASIBILITY=$feas"
for a in "$@"; do case $a in -DTREE2_USE_LEGACY=*|-DTREE2_MOTOR_FEASIBILITY=*) ;; *) D="$D $a";; esac; done
CX="g++ -std=c++17 -O2 -Wall -Wextra -Wpedantic -Werror=return-type $D -I$ST"
for f in Tree1PathController Tree2MotorController RouteCommandParser; do $CX -fno-exceptions -c $ST/$f.cpp -o $O/$f.o; done
A="$O/Tree1PathController.o $O/Tree2MotorController.o $O/RouteCommandParser.o"
$CX -I$S/tests/arduino_stubs $S/tests/controller_cycle_tests.cpp $ST/OdometryModel.cpp $ST/TaskTimer.cpp $A -o $O/controller_cycle_tests
$CX $S/tests/tree2_feasibility_tests.cpp $A -o $O/tree2_feasibility_tests
$CX $S/tests/route_command_tests.cpp $A -o $O/route_command_tests
$CX $S/tests/processing_parity.cpp $A -o $O/processing_parity
$CX $S/tests/tree1_feedback_tests.cpp $A -o $O/tree1_feedback_tests
echo "## $name ($D)"; $O/controller_cycle_tests | tail -1; $O/tree1_feedback_tests | tail -1; $O/route_command_tests | tail -1; $O/tree2_feasibility_tests | tail -1
