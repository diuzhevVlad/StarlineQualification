xhost +local:docker
docker run --rm -it --net=host \
  --user $(id -u):$(id -g) \
  -e DISPLAY=$DISPLAY \
  -v /tmp/.X11-unix:/tmp/.X11-unix \
  -v "$(dirname "$0")/..":/ws \
  starline-qual:humble-desktop