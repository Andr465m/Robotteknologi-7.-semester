#!/bin/bash
set -e
PX4=/workspace/A_Testsite/PX4-Autopilot
AF=40031_gz_rc_cessna_stereo
DIR=$PX4/ROMFS/px4fmu_common/init.d-posix/airframes

cp -f /workspace/A_Testsite/airframes/$AF $DIR/$AF
grep -q "$AF" $DIR/CMakeLists.txt || \
  sed -i "/^[[:space:]]*4003_gz_rc_cessna\$/a\\    ${AF}" $DIR/CMakeLists.txt

ln -sfn ../../../../../models/rc_cessna_stereo $PX4/Tools/simulation/gz/models/rc_cessna_stereo