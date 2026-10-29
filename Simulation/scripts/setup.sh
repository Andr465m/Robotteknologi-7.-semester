#!/bin/bash
# Hooks our airframe, models and world into the PX4 tree (idempotent).
set -e
A=/workspace/Simulation
PX4=$A/PX4-Autopilot
AF=40031_gz_rc_cessna_stereo
DIR=$PX4/ROMFS/px4fmu_common/init.d-posix/airframes
GZ=$PX4/Tools/simulation/gz

if [ ! -f $PX4/Makefile ] || [ ! -d $GZ/worlds ]; then
  echo "ERROR: PX4 source missing in PX4-Autopilot. Run on the host (WSL):"
  echo "  git -c core.autocrlf=false submodule update --init --recursive"
  exit 1
fi

# tr strips Windows line endings (a CRLF airframe makes PX4's startup fail)
tr -d '\r' < $A/airframes/$AF > $DIR/$AF
grep -q "$AF" $DIR/CMakeLists.txt || \
  sed -i "/^[[:space:]]*4003_gz_rc_cessna\$/a\\    ${AF}" $DIR/CMakeLists.txt

ln -sfn ../../../../../models/rc_cessna_stereo $GZ/models/rc_cessna_stereo
ln -sfn ../../../../../models/stereo_field_ground $GZ/models/stereo_field_ground
ln -sfn ../../../../../worlds/stereo_field.sdf $GZ/worlds/stereo_field.sdf

# Ground texture is generated (not in git); only needed once
TEX=$A/models/stereo_field_ground/materials/textures/ground.png
if [ ! -f "$TEX" ]; then
  mkdir -p "$(dirname "$TEX")"
  python3 $A/scripts/make_ground_texture.py "$TEX"
fi
