#!/usr/bin/env bash
set -euo pipefail

if (( $# > 0 )); then
    echo "Usage: bash tools/run_costcritic_x86.sh" >&2
    exit 2
fi

if [[ $(uname -s) != Linux || $(uname -m) != x86_64 ]]; then
    echo "Run this benchmark on a native x86_64 Linux host." >&2
    exit 1
fi

docker_cmd=(docker)
if ! command -v docker >/dev/null; then
    echo "Docker is missing. On Ubuntu: sudo apt-get update && sudo apt-get install -y docker.io docker-buildx" >&2
    exit 1
fi
if ! docker info >/dev/null 2>&1; then
    echo "Trying Docker through sudo." >&2
    docker_cmd=(sudo docker)
fi
engine=$("${docker_cmd[@]}" info --format '{{.OSType}}/{{.Architecture}}')
if [[ $engine != linux/x86_64 && $engine != linux/amd64 ]]; then
    echo "Expected a Linux amd64 Docker engine, got $engine." >&2
    exit 1
fi
if ! "${docker_cmd[@]}" buildx version >/dev/null 2>&1; then
    echo "Docker Buildx is missing. Install docker-buildx (Ubuntu) or docker-buildx-plugin (Docker's apt repository)." >&2
    exit 1
fi

repo=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
cd "$repo"
jobs=${BUILD_JOBS:-2}
if [[ ! $jobs =~ ^[1-9][0-9]*$ ]]; then
    echo "BUILD_JOBS must be a positive integer." >&2
    exit 2
fi
nav2_revision=$(<nav2/current/upstream.sha)
mkdir -p nav2/runs
results=$(mktemp -d "$repo/nav2/runs/$(date -u +%Y%m%dT%H%M%SZ)-x86_64-XXXXXX")
# mktemp creates a private directory. The container runs as the host caller.
ids=$(mktemp -d)
trap 'rm -rf -- "$ids"' EXIT
echo "Results: $results" >&2

{
    printf 'Started UTC: %s\n' "$(date -u +%FT%TZ)"
    printf 'Fleet MPPI: %s\n' "$(git rev-parse HEAD)"
    printf 'Nav2: %s\n' "$nav2_revision"
    printf 'Build jobs: %s\n' "$jobs"
    printf 'Kernel: %s\n' "$(uname -sr)"
    cat /etc/os-release
    LC_ALL=C lscpu
    "${docker_cmd[@]}" version --format 'Docker engine: {{.Server.Version}}'
} > "$results/environment.txt"

for target in costcritic-upstream costcritic-patched; do
    "${docker_cmd[@]}" buildx build --load --progress=plain --platform=linux/amd64 \
        --file nav2/Dockerfile --target "$target" --iidfile "$ids/$target" \
        --build-arg "NAV2_REVISION=$nav2_revision" --build-arg "BUILD_JOBS=$jobs" . \
        2>&1 | tee -a "$results/build.log" >&2
done
upstream_image=$(<"$ids/costcritic-upstream")
patched_image=$(<"$ids/costcritic-patched")
printf 'Upstream image: %s\nPatched image: %s\n' \
    "$upstream_image" "$patched_image" >> "$results/environment.txt"

container_user="$(id -u):$(id -g)"
if [[ $("${docker_cmd[@]}" info --format '{{json .SecurityOptions}}') == *rootless* ]]; then
    container_user=0:0
fi
container=("${docker_cmd[@]}" run --rm --platform=linux/amd64 --network=none
    --user "$container_user" --env HOME=/tmp --volume "$results:/results")
"${container[@]}" "$patched_image" bash -ec '
    cat /etc/os-release
    gcc --version
    dpkg-query -W "ros-rolling-*" libbenchmark-dev
' >> "$results/environment.txt"

bench=/ws/build/nav2_mppi_controller/fleet_benchmark
flags=(--benchmark_min_time=0.20s --benchmark_repetitions=5
    --benchmark_enable_random_interleaving=true --benchmark_out_format=json)
run_benchmark() {
    local image=$1
    shift
    "${container[@]}" "$image" bash -ec 'source /ws/install/setup.bash && exec "$@"' bash "$@"
}

run_benchmark "$upstream_image" "$bench/fleet_cost_critic" --benchmark_filter='mask:0/' \
    "${flags[@]}" --benchmark_out=/results/upstream.json 2>&1 | tee "$results/upstream.log" >&2
run_benchmark "$patched_image" "$bench/fleet_cost_equivalence" \
    2>&1 | tee "$results/equivalence.txt" >&2
run_benchmark "$patched_image" "$bench/fleet_cost_critic" \
    "${flags[@]}" --benchmark_out=/results/paired.json 2>&1 | tee "$results/paired.log" >&2
"${container[@]}" "$patched_image" python3 /ws/report_costcritic.py /results \
    > "$results/summary.md"

printf '%s\n' "${results#"$repo/"}"
