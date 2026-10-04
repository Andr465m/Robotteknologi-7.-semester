# Robotteknologi-7.-semester
AAU 2026 ROB7 group 761 project repo for fixed wing roll mitigation 



# T1
cd ~/Documents/GitHub/Robotteknologi-7.-semester
xhost +local:docker
docker compose -f docker-compose.yml -f docker-compose.gpu.yml run --rm --name px4_dev px4

QGC

# T2
docker exec -it px4_dev bash
export XDG_RUNTIME_DIR=/tmp/runtime-root
ros2 run rqt_image_view rqt_image_view /world/default/model/rc_cessna_stereo_0/link/left_camera_link/sensor/left_camera/image


mby
git clone --recurse-submodules <your repo url>
docker compose build        # ~17 min the first time
docker compose run --rm --name px4_dev px4
