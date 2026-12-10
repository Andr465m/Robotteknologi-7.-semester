#!/bin/bash
# Hooks the airframe, models and worlds into the PX4 tree (idempotent).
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

tr -d '\r' < $A/airframes/$AF > $DIR/$AF      # a CRLF airframe breaks PX4's startup
grep -q "$AF" $DIR/CMakeLists.txt || \
  sed -i "/^[[:space:]]*4003_gz_rc_cessna\$/a\\    ${AF}" $DIR/CMakeLists.txt

WORLD=${PX4_GZ_WORLD:-stereo_field}
python3 $A/scripts/make_terrain.py --site $WORLD --if-missing
python3 $A/scripts/make_plane.py --span ${PLANE_SPAN:-4.8} ${PLANE_BASELINE:+--baseline $PLANE_BASELINE}

# a correct link is kept: on a Windows drive (WSL) a link to a folder cannot be replaced
link() { [ "$(readlink "$2")" = "$1" ] || ln -sfn "$1" "$2"; }
for m in $A/models/*/; do
  n=$(basename $m); t=$n
  [ $n = rc_cessna_stereo ] && t=rc_cessna_stereo_scaled
  link ../../../../../models/$t $GZ/models/$n
done
for w in $A/worlds/*.sdf; do
  link ../../../../../worlds/$(basename $w) $GZ/worlds/$(basename $w)
done

TEX=$A/models/stereo_field_ground/materials/textures/ground.png
if [ ! -f "$TEX" ]; then
  mkdir -p "$(dirname "$TEX")"
  python3 $A/scripts/make_ground_texture.py "$TEX"
fi
