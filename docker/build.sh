docker build \
    --build-arg USER_ID=$(id -u) \
    --build-arg GROUP_ID=$(id -g) \
    --build-arg USERNAME=dev \
    $(dirname "$0") \
    -t starline-qual:humble-desktop \
    -f $(dirname "$0")/Dockerfile
