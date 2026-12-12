#!/usr/bin/env bash
# Deploys 'ros2-thermal-allfiles' from Docker Hub (compose.dockerhub.yaml): pulls the image
# tinguyen2024/ros2-thermal-allfiles:v.1.9 (public: no login), creates and starts the container, and
# checks it. Nothing is built: this script and compose.dockerhub.yaml, in one folder, are all it needs.
#
#   ./deploy-dockerhub.sh              # the first time: pull, create and start, check
#   ./deploy-dockerhub.sh --replace    # later: a new container, e.g. from a newer image (the old one's runs go)
#   T2_IMAGE=tinguyen2024/ros2-thermal-allfiles:<tag> ./deploy-dockerhub.sh --replace   # another tag
#
# The image is the one compose.dockerhub.yaml names: to change the default tag, change it there.
#
# It mounts this folder's openpi/data at /data (the pi0.5 model for the GPU test openpi; made here if
# missing), and shares as /workspace/.fan the folder t2-fan-helper watches if it is installed, else this
# folder's workspace/.fan (T2_FAN_DIR overrides). HOW-TO-DEPLOY-DOCKERHUB.md has the steps around it.
set -euo pipefail
cd "$(dirname "$(readlink -f "$0")")"

NAME=ros2-thermal-allfiles
COMPOSE=(docker compose -f compose.dockerhub.yaml)

die() { printf '%s\n' "$*" >&2; exit 1; }
usage() { echo "usage: $0 [--replace]   ($0 --help says more)" >&2; exit 2; }

replace=false
[ $# -le 1 ] || usage
case "${1:-}" in
  "") ;;
  --replace) replace=true ;;
  -h|--help) awk 'NR > 1 && !/^#/ {exit} NR > 1 {sub(/^# ?/, ""); print}' "$0"; exit 0 ;;
  *) usage ;;
esac

# ----------------------------------------------------------------------------------- the machine
[ "$(uname -m)" = aarch64 ] || die "The image is built for Jetson Thor (arm64): this machine is $(uname -m)."
[ -x /usr/bin/tegrastats ] ||
  die "No /usr/bin/tegrastats, which the container mounts: it runs on a Jetson (Jetson Linux R39, JetPack 7)."
command -v docker >/dev/null || die "No docker: install Docker Engine with its Compose plugin."
docker info >/dev/null 2>&1 ||
  die "Can't reach Docker: is it running, and are you in the docker group? (sudo usermod -aG docker \$USER, then log out and back in)"
docker compose version >/dev/null 2>&1 || die "No 'docker compose': install the Docker Compose v2 plugin."
runtimes=$(docker info --format '{{range $k, $v := .Runtimes}}{{$k}} {{end}}')
case " $runtimes " in
  *" nvidia "*) ;;
  *) die "Docker has no nvidia runtime (it has: $runtimes). Install the NVIDIA Container Toolkit, then:
  sudo nvidia-ctk runtime configure --runtime=docker && sudo systemctl restart docker" ;;
esac
# T2_IMAGE if set, else compose.dockerhub.yaml's default: the pull and the container use the same.
T2_IMAGE=$("${COMPOSE[@]}" config --images)
export T2_IMAGE

# ---------------------------------------------------------------------- a container already there
exists=false
if docker container inspect "$NAME" >/dev/null 2>&1; then
  exists=true
  if ! $replace; then
    cat >&2 <<EOF
$NAME already exists ($(docker inspect -f '{{.State.Status}}, from {{.Config.Image}}' "$NAME")).
Replacing it makes a new container from $T2_IMAGE, and whatever was written in the
old one since it was made (runs, edits) is lost. Copy what you want to keep first, for example:

  docker cp $NAME:/workspace/runs ./allfiles-runs

then run: $0 --replace
To start the existing container instead: docker start $NAME
EOF
    exit 1
  fi
  case $(docker top "$NAME" 2>/dev/null || true) in
    *run_soak.sh*) die "A soak is running in $NAME: let it end, or stop it, before replacing the container." ;;
  esac
fi

# ------------------------------------------------------------------------------------- the image
if ! docker image inspect "$T2_IMAGE" >/dev/null 2>&1; then
  free=$(df -P -BG "$(docker info --format '{{.DockerRootDir}}')" 2>/dev/null | awk 'NR == 2 {print int($4)}' || true)
  [ -z "$free" ] || [ "$free" -ge 50 ] ||
    echo "Warning: $free GB free for Docker, and the image needs about 50 GB while it is pulled." >&2
fi
echo "Pulling $T2_IMAGE (the first time, about 12 GB to download)..."
if ! docker pull "$T2_IMAGE"; then
  docker image inspect "$T2_IMAGE" >/dev/null 2>&1 ||
    die "Couldn't pull $T2_IMAGE: check the network, and the tag at https://hub.docker.com/r/tinguyen2024/ros2-thermal-allfiles/tags"
  echo "Couldn't pull $T2_IMAGE: using the copy already here." >&2
fi

# ---------------------------------------------------------------------- the host folders it mounts
mkdir -p openpi/data workspace/.fan   # made here so they are yours: Docker would make them root's
# The fan helper's folder: the one t2-fan-helper (host/install_fan_helper.sh) watches, wherever it was
# installed from, so that the console's Fan card reaches it.
helper=$(systemctl cat t2-fan-helper.service 2>/dev/null |
           sed -n 's/^ExecStart=.* --dir \([^ ]*\).*$/\1/p' | tail -n 1 || true)
if [ -n "${T2_FAN_DIR:-}" ]; then
  mkdir -p "$T2_FAN_DIR"
  T2_FAN_DIR=$(readlink -f "$T2_FAN_DIR")
elif [ -n "$helper" ] && [ -d "$helper" ]; then
  T2_FAN_DIR=$helper
else
  T2_FAN_DIR=$PWD/workspace/.fan
fi
export T2_FAN_DIR
if [ -z "$helper" ]; then
  fan="t2-fan-helper isn't installed: the Fan card shows the fan, but can't set its speed (./host/install_fan_helper.sh)"
elif [ "$helper" = "$T2_FAN_DIR" ]; then
  fan="the folder t2-fan-helper watches: the Fan card can set the speed"
else
  fan="t2-fan-helper watches $helper instead: the Fan card can't set the speed"
fi

# --------------------------------------------------------------------------------- the container
if $exists; then
  echo "Removing the old $NAME..."
  docker stop "$NAME" >/dev/null
  docker rm "$NAME" >/dev/null
fi
echo "Starting $NAME..."
"${COMPOSE[@]}" up -d
sleep 2
if [ "$(docker inspect -f '{{.State.Status}}' "$NAME" 2>/dev/null)" != running ]; then
  docker logs --tail 20 "$NAME" >&2 || true
  die "$NAME didn't stay up: its last lines are above."
fi
"${COMPOSE[@]}" ps
echo "Fan folder: $T2_FAN_DIR, as /workspace/.fan ($fan)"

# ------------------------------------------------------------------------------------- the check
echo
echo "Checking it: GPU, ROS 2, TensorRT, stress-ng, tegrastats, openpi..."
docker exec "$NAME" bash -c 'set -e
  python3 -c "import torch, rclpy, tensorrt; print(\"GPU:\", torch.cuda.get_device_name(0), \"| CUDA:\", torch.cuda.is_available(), \"| TensorRT:\", tensorrt.__version__)"
  stress-ng --version | cut -d" " -f1-3
  timeout 2 tegrastats | head -1 | cut -c1-60' ||
  die "The check failed: see 'If something goes wrong' in HOW-TO-DEPLOY-DOCKERHUB.md."
docker exec "$NAME" python3 openpi_load.py --check ||
  echo "(openpi is optional: without it, the soak's GPU test is gpu_burn. HOW-TO-DEPLOY-DOCKERHUB.md, step 4)"

cat <<EOF

$NAME is up, from $T2_IMAGE, and starts again by itself after a reboot.
  docker exec -it $NAME bash                   a shell in it, in /workspace (run_soak.sh, soak_ui.py, runs/)
  docker exec -d $NAME bash -c 'exec python3 soak_ui.py >> /tmp/soak_ui.log 2>&1'
                                                          the soak console: then open http://localhost:8080
                                                          (start it again after every restart of the container)
  docker cp $NAME:/workspace/runs/<run> .      a run's results, onto this machine
EOF
