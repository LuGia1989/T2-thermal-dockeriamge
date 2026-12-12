#!/usr/bin/env bash
# The GPU test openpi's π0.5 robot policy, kept in this folder: its model and data, its TensorRT
# engines, and their benchmark (openpi/README.md). The code is the openpi-so101 demo's (openpi/so101);
# the model, the tokenizer, the calibration dataset and the engines are in openpi/data (out of git),
# which compose.allfiles.yaml mounts at /data in ros2-thermal-allfiles.
#
#   ./openpi.sh setup [DIR]          copy the model, tokenizer and dataset into openpi/data (7.6 GB, once)
#                                    from the openpi-so101 demo's data folder (default ../demos/openpi-so101/data)
#   ./openpi.sh build [RECIPE...]    build TensorRT engines into openpi/data/openpi/trt/<recipe>, then check
#                                    their actions against PyTorch: fp8 (the default, what the soak runs),
#                                    bf16, fp8_nvfp4, nvfp4, or all (fp8 6 min, bf16 4, fp8_nvfp4 31)
#   ./openpi.sh bench [ARGS...]      benchmark PyTorch and every engine set built: speed, and the actions
#                                    against PyTorch's (./openpi.sh bench --help); results in openpi/bench/
#   ./openpi.sh shell                a shell in the same container
#
# Each runs in a container of its own from the image the ros2-thermal-allfiles container runs (built by
# ./start-allfiles.sh, or pulled by ./deploy-dockerhub.sh; OPENPI_IMAGE=<image> names another), so the
# engines match the TensorRT that loads them. It has this folder's code (openpi/so101, workspace/), or the
# image's own where this folder has none, openpi/data at /data, and what it writes is owned by you. build
# and bench need the GPU to themselves: they stop if a soak or another GPU load is running.
set -euo pipefail
cd "$(dirname "$(readlink -f "$0")")"
ROOT=$PWD
# OPENPI_IMAGE, else the ros2-thermal-allfiles container's image, else the image on Docker Hub.
IMAGE=${OPENPI_IMAGE:-$(docker inspect -f '{{.Config.Image}}' ros2-thermal-allfiles 2>/dev/null || true)}
IMAGE=${IMAGE:-tinguyen2024/ros2-thermal-allfiles:v.1.9}
DATA=$ROOT/openpi/data
CONFIG=pi05_so101_smoke                               # the demo's 200-step SO-101 fine-tune of pi0.5
CKPT=openpi/checkpoints/$CONFIG/smoke/200             # its checkpoint, under openpi/data (/data in the container)
DATASET=lerobot/svla_so101_pickplace                  # the frames the engines are calibrated and checked on,
BASE_CAMERA=up                                        # with the cameras the demo built and benchmarked them with
WRIST_CAMERA=side
RECIPES="fp8 bf16 fp8_nvfp4 nvfp4"

usage() { sed -n '7,14p' "$0" | sed 's/^# \{0,1\}//' >&2; exit 2; }

need_image() {
  docker image inspect "$IMAGE" >/dev/null 2>&1 ||
    { echo "No $IMAGE image: build it with ./start-allfiles.sh, or pull it with ./deploy-dockerhub.sh." >&2; exit 1; }
}

need_data() {
  [ -f "$DATA/$CKPT/model.safetensors" ] || { echo "No pi0.5 model in openpi/data: run ./openpi.sh setup first." >&2; exit 1; }
}

gpu_free() {
  # Processes in containers show on the host too.
  local busy
  busy=$(pgrep -af 'run_soak\.sh|gpu_burn\.py|openpi_load\.py|pi05_trt\.py|openpi_bench\.py|quant_bench\.py|so101/run\.py' || true)
  if [ -n "$busy" ]; then
    echo "The GPU is in use, so not starting:" >&2
    echo "$busy" | cut -c1-160 >&2
    exit 1
  fi
}

MOUNTS=()
run() {   # run "$@" in a fresh container: the first word is the program
  local tty=() code=()
  [ -t 0 ] && [ -t 1 ] && tty=(-t)
  # This folder's code where it has it (a T2-thermal source folder), else the image's own copy (a folder
  # with only what ./deploy-dockerhub.sh needs): a missing folder would be mounted empty over the image's.
  if [ -f "$ROOT/openpi/so101/pi05_trt.py" ]; then code+=(-v "$ROOT/openpi/so101:/opt/so101:ro"); fi
  if [ -f "$ROOT/workspace/openpi_bench.py" ]; then code+=(-v "$ROOT/workspace:/workspace:ro"); fi
  mkdir -p "$ROOT/openpi/bench"   # made here so it is yours: Docker would make a missing one root's
  docker run --rm -i "${tty[@]}" --runtime nvidia --ipc host \
    --ulimit memlock=-1 --ulimit stack=67108864 \
    --user "$(id -u):$(id -g)" -e USER=openpi -e HOME=/data/home \
    -e OPENPI_DATA_HOME=/data/openpi_cache -e HF_HOME=/data/hf -e HF_LEROBOT_HOME=/data/lerobot \
    -e HF_HUB_OFFLINE=1 -e HF_DATASETS_OFFLINE=1 \
    -e SO101_DATASET="$DATASET" -e SO101_BASE_CAMERA="$BASE_CAMERA" -e SO101_WRIST_CAMERA="$WRIST_CAMERA" \
    -v "$DATA:/data" "${code[@]}" \
    -v "$ROOT/openpi/bench:/bench" -v /etc/localtime:/etc/localtime:ro "${MOUNTS[@]}" \
    -w /workspace --entrypoint "$1" "$IMAGE" "${@:2}"
}

setup() {
  local src=${1:-../demos/openpi-so101/data}
  [ -f "$src/$CKPT/model.safetensors" ] || { echo "No pi0.5 model in $src/$CKPT" >&2; exit 1; }
  src=$(readlink -f "$src")
  mkdir -p "$DATA/home" "$DATA/openpi/trt"
  echo "Copying the model (not its 13.5 GB optimizer state), tokenizer and dataset from $src ..."
  (cd "$src" && rsync -aR --info=progress2 \
    "$CKPT/model.safetensors" "$CKPT/metadata.pt" "$CKPT/assets" "openpi/assets/$CONFIG" \
    openpi_cache/big_vision "lerobot/$DATASET" "hf/hub/datasets--${DATASET//\//--}" "$DATA/")
  echo "Comparing the model with the original..."
  cmp "$src/$CKPT/model.safetensors" "$DATA/$CKPT/model.safetensors"
  echo "Done: $(du -sh "$DATA" | cut -f1) in openpi/data. Next: ./openpi.sh build"
}

build() {
  local list=("$@") r
  [ ${#list[@]} -eq 0 ] && list=(fp8)
  [ "${list[*]}" = all ] && read -ra list <<< "$RECIPES"
  for r in "${list[@]}"; do
    case " $RECIPES " in *" $r "*) ;; *) echo "Unknown recipe '$r': $RECIPES, or all" >&2; exit 2 ;; esac
  done
  need_image; need_data; gpu_free
  local trt=$DATA/openpi/trt version
  mkdir -p "$trt"
  version=$(run python3 -c 'import tensorrt; print(tensorrt.__version__)' | tail -1)
  for r in "${list[@]}"; do
    # Built beside the old engines, which stay until the new ones are complete.
    local tmp=$trt/.building-$r t0=$SECONDS
    rm -rf "$tmp"; mkdir -p "$tmp"
    echo "=== $r: building (TensorRT $version), log in openpi/data/openpi/trt/$r/build.log"
    if ! run python3 /opt/so101/pi05_trt.py build --policy-config "$CONFIG" --policy-dir "/data/$CKPT" \
        --recipe "$r" --out "/data/openpi/trt/.building-$r" \
        --dataset "$DATASET" --base-camera "$BASE_CAMERA" --wrist-camera "$WRIST_CAMERA" 2>&1 | tee "$tmp/build.log"; then
      echo "Building $r failed (log: openpi/data/openpi/trt/.building-$r/build.log); the engines in" \
           "openpi/data/openpi/trt/$r, if any, are as they were." >&2
      exit 1
    fi
    printf 'recipe %s, built %s on %s with TensorRT %s (%s), in %d min\n' "$r" "$(date '+%F %T %Z')" \
      "$(hostname)" "$version" "$IMAGE" $(( (SECONDS - t0 + 30) / 60 )) > "$tmp/built.txt"
    rm -rf "$trt/$r.old"
    [ -d "$trt/$r" ] && mv "$trt/$r" "$trt/$r.old"
    mv "$tmp" "$trt/$r"
    rm -rf "$trt/$r.old"
    echo "=== $r: built in $(( (SECONDS - t0 + 30) / 60 )) min, engines in openpi/data/openpi/trt/$r"
  done
}

bench() {
  local args=() name dir i=0
  # --engine-dir NAME=DIR with DIR on the host (engines built elsewhere): mounted read-only for the container.
  while [ $# -gt 0 ]; do
    if [ "$1" = --engine-dir ] && [ $# -ge 2 ] && [ -d "${2#*=}" ]; then
      name=${2%%=*}; dir=$(readlink -f "${2#*=}"); i=$((i + 1))
      MOUNTS+=(-v "$dir:/compare/$i:ro"); args+=(--engine-dir "$name=/compare/$i"); shift 2
    else
      args+=("$1"); shift
    fi
  done
  case " ${args[*]} " in *" -h "*|*" --help "*) need_image; run python3 /workspace/openpi_bench.py --help; return ;; esac
  need_image; need_data; gpu_free
  local stamp; stamp=$(date +%Y%m%d_%H%M%S)
  mkdir -p "$ROOT/openpi/bench/$stamp"
  run python3 /workspace/openpi_bench.py --out "/bench/$stamp" "${args[@]}" 2>&1 | tee "$ROOT/openpi/bench/$stamp/bench.log"
}

cmd=${1:-}
[ $# -gt 0 ] && shift
case "$cmd" in
  setup) setup "$@" ;;
  build) build "$@" ;;
  bench) bench "$@" ;;
  shell) need_image; run bash ;;
  *) usage ;;
esac
