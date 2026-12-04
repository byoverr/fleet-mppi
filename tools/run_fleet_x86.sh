#!/usr/bin/env bash
set -euo pipefail

profile=${1:-full}
if (( $# > 1 )) || [[ $profile != full && $profile != smoke ]]; then
    echo "Usage: bash tools/run_fleet_x86.sh [full|smoke]" >&2
    exit 2
fi
platform=linux/amd64
engine_arch='x86_64|amd64'
if [[ $(uname -s) == Darwin && $(uname -m) == arm64 ]]; then
    platform=linux/arm64
    engine_arch='aarch64|arm64'
elif [[ $(uname -s) != Linux || $(uname -m) != x86_64 ]]; then
    echo "Use a native Linux x86-64 host or an Apple Silicon Mac with Docker Desktop." >&2
    exit 1
fi

docker_cmd=(docker)
if ! command -v docker >/dev/null; then
    echo "Install docker.io and docker-buildx on Ubuntu before running this script." >&2
    exit 1
fi
if ! docker info >/dev/null 2>&1; then
    docker_cmd=(sudo docker)
fi
cleanup_cmd=("${docker_cmd[@]}")
if command -v timeout >/dev/null; then
    cleanup_cmd=(timeout -k 5s 30s "${docker_cmd[@]}")
fi
engine=$("${docker_cmd[@]}" info --format '{{.OSType}}/{{.Architecture}}')
if [[ ! $engine =~ ^linux/($engine_arch)$ ]]; then
    echo "Unexpected Docker engine for $platform: $engine" >&2
    exit 1
fi
"${docker_cmd[@]}" buildx version >&2
jobs=${BUILD_JOBS:-2}
workers=${FLEET_WORKERS:-4}
if [[ ! $jobs =~ ^[1-9][0-9]?$ || ! $workers =~ ^[1-9][0-9]?$ ]]; then
    echo "BUILD_JOBS and FLEET_WORKERS must be positive integers below 100." >&2
    exit 2
fi

repo=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
cd "$repo"
output_dir=${FLEET_OUTPUT_DIR:-"$HOME"}
mkdir -p "$output_dir"
output_dir=$(cd "$output_dir" && pwd -P)
tmp_root=$(cd "${TMPDIR:-/tmp}" && pwd -P)
results=$(mktemp -d "$tmp_root/fleet-mppi-$(date -u +%Y%m%dT%H%M%SZ)-XXXXXX")
id=${results##*/}
id_lower=$(printf '%s' "$id" | tr '[:upper:]' '[:lower:]')
builder="$id_lower"
runtime="$id_lower-run"
upstream_image="$id_lower:upstream"
patched_image="$id_lower:patched"
buildkit_image=moby/buildkit:buildx-stable-1
buildkit_owned_id=
builder_created=0
nav2_revision=$(<nav2/current/upstream.sha)

clean_docker() {
    local failed=0
    local tag
    "${cleanup_cmd[@]}" info --format '{{.ServerVersion}}' || return 1
    if [[ $("${cleanup_cmd[@]}" container inspect --format '{{index .Config.Labels "org.fleet-mppi.run"}}' \
        "$runtime" 2>/dev/null) == "$id" ]]; then
        "${cleanup_cmd[@]}" container rm -f "$runtime" || failed=1
    fi
    for tag in "$patched_image" "$upstream_image"; do
        if [[ $("${cleanup_cmd[@]}" image inspect --format '{{index .Config.Labels "org.fleet-mppi.run"}}' \
            "$tag" 2>/dev/null) == "$id" ]]; then
            "${cleanup_cmd[@]}" image rm --no-prune "$tag" || failed=1
        fi
    done
    if (( builder_created )); then
        "${cleanup_cmd[@]}" buildx rm --force "$builder" || failed=1
    fi
    if [[ -n $buildkit_owned_id ]] &&
        [[ $("${cleanup_cmd[@]}" image inspect --format '{{.Id}}' "$buildkit_image" 2>/dev/null) == "$buildkit_owned_id" ]]; then
        "${cleanup_cmd[@]}" image rm --no-prune "$buildkit_image" || failed=1
    fi
    return "$failed"
}

remove_run_files() {
    # Delete the expected files from this mktemp directory only.
    [[ $id == fleet-mppi-* && $results == "$tmp_root/$id" &&
        ! -L $results && ! -L $results/commands ]] || return 1
    rm -f -- "$results/"{build.log,cleanup.log,environment.txt,status.txt,plan.csv,fleet.log} \
        "$results/"{upstream.json,paired.json,upstream.log,paired.log,equivalence.txt,costcritic.md,summary.md} \
        "$results"/commands/*.csv || return 1
    if [[ -d $results/commands ]]; then
        rmdir -- "$results/commands" || return 1
    fi
    rmdir -- "$results"
}

finalize() {
    local original_status=$1 status=$1 cleanup_status=0 archive
    trap - EXIT
    trap '' INT TERM HUP
    clean_docker >"$results/cleanup.log" 2>&1 || cleanup_status=$?
    if (( status == 0 && cleanup_status != 0 )); then status=$cleanup_status; fi
    printf 'benchmark_exit=%s\ncleanup_exit=%s\n' "$original_status" "$cleanup_status" >"$results/status.txt"
    archive="$output_dir/$id.tar.gz"
    if tar -czf "$archive.partial" -C "$tmp_root" "$id" &&
        tar -tzf "$archive.partial" >/dev/null &&
        mv "$archive.partial" "$archive"; then
        if ! remove_run_files; then
            echo "Archive is ready. Temporary files remain at $results" >&2
            status=1
        fi
        printf '%s\n' "$archive"
    else
        echo "Archive failed. Results kept at $results" >&2
        status=1
    fi
    if (( cleanup_status != 0 )); then
        echo "Docker cleanup needs attention. See cleanup.log in the archive." >&2
    fi
    exit "$status"
}
trap 'finalize "$?"' EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
trap 'exit 129' HUP
echo "Working directory: $results" >&2

{
    printf 'Started UTC: %s\n' "$(date -u +%FT%TZ)"
    printf 'Fleet MPPI: %s\n' "$(git rev-parse HEAD)"
    printf 'Nav2: %s\nProfile: %s\nPlatform: %s\nBuild jobs: %s\nFleet workers: %s\n' \
        "$nav2_revision" "$profile" "$platform" "$jobs" "$workers"
    uname -smr
    if [[ $(uname -s) == Linux ]]; then
        cat /etc/os-release
        LC_ALL=C lscpu
    else
        sw_vers
    fi
    "${docker_cmd[@]}" version --format 'Docker engine: {{.Server.Version}}'
} >"$results/environment.txt"

if ! "${docker_cmd[@]}" image inspect "$buildkit_image" >/dev/null 2>&1; then
    "${docker_cmd[@]}" pull "$buildkit_image" 2>&1 | tee -a "$results/build.log" >&2
    buildkit_owned_id=$("${docker_cmd[@]}" image inspect --format '{{.Id}}' "$buildkit_image")
fi
"${docker_cmd[@]}" buildx create --name "$builder" --driver docker-container \
    --driver-opt "image=$buildkit_image" >>"$results/build.log"
builder_created=1

for variant in upstream patched; do
    "${docker_cmd[@]}" buildx build --builder "$builder" --load --progress=plain \
        --platform "$platform" --file nav2/Dockerfile --target "costcritic-$variant" \
        --tag "$id_lower:$variant" --label "org.fleet-mppi.run=$id" --provenance=false \
        --build-arg "NAV2_REVISION=$nav2_revision" --build-arg "BUILD_JOBS=$jobs" . \
        2>&1 | tee -a "$results/build.log" >&2
    "${docker_cmd[@]}" image inspect --format '{{.Id}}' "$id_lower:$variant" >>"$results/environment.txt"
done

container_user="$(id -u):$(id -g)"
if [[ $("${docker_cmd[@]}" info --format '{{json .SecurityOptions}}') == *rootless* ]]; then
    container_user=0:0
fi
container=("${docker_cmd[@]}" run --rm --name "$runtime" --platform "$platform" --network none
    --label "org.fleet-mppi.run=$id" --user "$container_user" --env HOME=/tmp --volume "$results:/results")
"${container[@]}" "$patched_image" bash -ec '
    cat /etc/os-release
    gcc --version
    dpkg-query -W "ros-rolling-*" libbenchmark-dev
' >>"$results/environment.txt"

bench=/ws/build/nav2_mppi_controller/fleet_benchmark
run() {
    local image=$1
    shift
    "${container[@]}" "$image" bash -ec 'source /ws/install/setup.bash && exec "$@"' bash "$@"
}

if [[ $profile == full ]]; then
    flags=(--benchmark_min_time=0.20s --benchmark_repetitions=5
        --benchmark_enable_random_interleaving=true --benchmark_out_format=json)
    run "$upstream_image" "$bench/fleet_cost_critic" --benchmark_filter='mask:0/' \
        "${flags[@]}" --benchmark_out=/results/upstream.json >"$results/upstream.log" 2>&1
    run "$patched_image" "$bench/fleet_cost_equivalence" >"$results/equivalence.txt" 2>&1
    run "$patched_image" "$bench/fleet_cost_critic" "${flags[@]}" \
        --benchmark_out=/results/paired.json >"$results/paired.log" 2>&1
    "${container[@]}" "$patched_image" python3 /ws/report_costcritic.py /results >"$results/costcritic.md"
fi

mkdir "$results/commands"
printf 'file,repeat,robots,workers,walls,batch,mode,periods\n' >"$results/plan.csv"
# Each case specifies robot count, wall count, and trajectory batch size.
cases=("1 0 125" "1 1 125" "1 0 2000" "1 1 2000")
for count in 4 8 16 32 64; do
    cases+=("$count $((count / 2)) 2000" "$count $count 2000")
done
repeats=3
periods=60
if [[ $profile == smoke ]]; then
    cases=("1 1 125" "4 2 2000")
    repeats=1
    periods=3
fi
modes=(upstream patched_off patched_on)
for ((repeat=0; repeat<repeats; ++repeat)); do
    for spec in "${cases[@]}"; do
        read -r count walls batch <<<"$spec"
        active_workers=$((workers < count ? workers : count))
        for ((slot=0; slot<3; ++slot)); do
            mode=${modes[(repeat + slot) % 3]}
            image=$patched_image
            mask=0
            case "$mode" in
                upstream) image=$upstream_image ;;
                patched_on) mask=1 ;;
            esac
            file="commands/rep$((repeat + 1))-n$count-w$walls-k$batch-$mode.csv"
            printf '%s,%s,%s,%s,%s,%s,%s,%s\n' "$file" "$((repeat + 1))" \
                "$count" "$active_workers" "$walls" "$batch" "$mode" "$periods" >>"$results/plan.csv"
            echo "Repeat $((repeat + 1))/$repeats: $mode, robots=$count, workers=$active_workers, at wall=$walls, batch=$batch" >&2
            run "$image" "$bench/fleet_periodic" "$count" "$active_workers" "$walls" "$batch" \
                "$mask" "$periods" "/results/$file" >>"$results/fleet.log" 2>&1
        done
    done
done
"${container[@]}" "$patched_image" python3 /ws/report_fleet_periodic.py /results >"$results/summary.md"
