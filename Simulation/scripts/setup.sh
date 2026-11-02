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

# Real-terrain worlds (scripts/make_terrain.py): the map data is not in git,
# it is downloaded on first use (about 1 min)
WORLD=${PX4_GZ_WORLD:-stereo_field}
if grep -q "model://${WORLD}_terrain" $A/worlds/$WORLD.sdf 2>/dev/null \
   && [ ! -d $A/models/${WORLD}_terrain/meshes ]; then
  python3 $A/scripts/make_terrain.py --site $WORLD
fi

# The plane at the wing span PLANE_SPAN [m] (default 1 = the RC Cessna):
# models/rc_cessna_stereo_scaled + its PX4 parameters (scripts/make_plane.py)
python3 $A/scripts/make_plane.py --span ${PLANE_SPAN:-1} ${PLANE_BASELINE:+--baseline $PLANE_BASELINE}

for m in $A/models/*/; do
  ln -sfn ../../../../../models/$(basename $m) $GZ/models/$(basename $m)
done
# PX4 spawns "rc_cessna_stereo": point it at the scaled copy
ln -sfn ../../../../../models/rc_cessna_stereo_scaled $GZ/models/rc_cessna_stereo
for w in $A/worlds/*.sdf; do
  ln -sfn ../../../../../worlds/$(basename $w) $GZ/worlds/$(basename $w)
done

# Ground texture is generated (not in git); only needed once
TEX=$A/models/stereo_field_ground/materials/textures/ground.png
if [ ! -f "$TEX" ]; then
  mkdir -p "$(dirname "$TEX")"
  python3 $A/scripts/make_ground_texture.py "$TEX"
fi
