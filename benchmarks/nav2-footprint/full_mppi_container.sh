#!/usr/bin/env bash
# Run inside an arm64 or amd64 ROS 2 Rolling container with Nav2 build dependencies.
set -euo pipefail

suite=/suite
repository=/bench/src/navigation2
results=${FLEET_RESULTS_DIR:-/results}
benchmark=/bench/build/nav2_mppi_controller/fleet_benchmark
jobs=${BUILD_JOBS:-4}
action=${1:-all}
profile=${2:-full}
if [[ ! $action =~ ^(all|baseline|variants|run)$ || ! $profile =~ ^(full|smoke)$ ]]; then
    echo "Usage: full_mppi_container.sh [all|baseline|variants|run] [full|smoke]" >&2
    exit 2
fi
export CMAKE_BUILD_PARALLEL_LEVEL=$jobs MAKEFLAGS=-j$jobs OMP_NUM_THREADS=1
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_LOG_DIR=/tmp/fleet-mppi-ros

load_ros() {
    # ROS setup scripts read unset shell variables.
    set +u
    source "$1"
    set -u
}

build() {
    cd /bench
    colcon build --base-paths /bench/src --executor sequential "$@" \
        --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
        -DENABLE_OPENMP=ON -DFLEET_MPPI_BENCHMARKS=ON
}

baseline() {
    mkdir -p "$repository"
    cp -a /input/upstream/. "$repository/"
    git -C "$repository" apply "$suite/nav2/current/benchmarks.patch"
    python3 "$suite/benchmarks/nav2-footprint/prepare_mppi_variants.py" \
        "$repository" "$suite/nav2/current/fleet_periodic.cpp" --stock
    sed -i '/^  fleet_cost_equivalence$/a\  fleet_periodic' \
        "$repository/nav2_mppi_controller/fleet_benchmark/CMakeLists.txt"
    build --packages-up-to nav2_mppi_controller
}

variants() {
    mkdir -p /bench/upstream-bin
    cp "$benchmark/"{fleet_periodic,fleet_cost_critic} /bench/upstream-bin/
    cp -a /bench/install/nav2_mppi_controller /bench/upstream-mppi
    git -C "$repository" apply "$suite/nav2/current/footprint.patch"
    python3 "$suite/benchmarks/nav2-footprint/prepare_mppi_variants.py" \
        "$repository" "$suite/nav2/current/fleet_periodic.cpp"
    load_ros /bench/install/setup.bash
    build --packages-select nav2_mppi_controller
}

upstream() {
    # Pluginlib uses the ament index to resolve the critics and motion-model libraries.
    AMENT_PREFIX_PATH="/bench/upstream-mppi:${AMENT_PREFIX_PATH:-}" \
        LD_LIBRARY_PATH="/bench/upstream-mppi/lib:${LD_LIBRARY_PATH:-}" "$@"
}

measure() {
    load_ros /bench/install/setup.bash
    mkdir -p "$results"
    {
        printf 'Nav2 commit: %s\n' "$(cat "$suite/benchmarks/nav2-footprint/nav2-revision.txt")"
        printf 'Profile: %s\nRMW: %s\n' "$profile" "$RMW_IMPLEMENTATION"
        uname -smr
        cat /etc/os-release
        gcc --version
        dpkg-query -W ros-rolling-rmw-cyclonedds-cpp libbenchmark-dev
        printf '\nUpstream library resolution\n'
        upstream ldd /bench/upstream-bin/fleet_periodic
    } >"$results/environment.txt"
    local mode mask repeat spec count walls batch workers slot file binary index
    : >"$results/equivalence.txt"
    local -a modes=(upstream patched_off full_mask aabb aabb_buffer aabb_cache full_mask_cache)
    if [[ $profile == full ]]; then
        for mask in 1 2 3 4 5; do
            echo "Equivalence variant $mask" >&2
            "$benchmark/fleet_cost_equivalence" "$mask" >"$results/equivalence-$mask.log" 2>&1
            printf '%s: ' "${modes[mask + 1]}" >>"$results/equivalence.txt"
            grep '^trajectories checked ' "$results/equivalence-$mask.log" >>"$results/equivalence.txt"
        done
        local -a flags=(--benchmark_min_time=0.20s --benchmark_repetitions=5
            --benchmark_enable_random_interleaving=true --benchmark_out_format=json)
        upstream /bench/upstream-bin/fleet_cost_critic \
            --benchmark_filter='mask:0/' "${flags[@]}" --benchmark_out="$results/upstream.json" \
            >"$results/costcritic-upstream.log" 2>&1
        "$benchmark/fleet_cost_critic" "${flags[@]}" --benchmark_out="$results/variants.json" \
            >"$results/costcritic-variants.log" 2>&1
    fi

    mkdir -p "$results/commands"
    printf 'file,repeat,robots,workers,walls,batch,mode,periods\n' >"$results/plan.csv"
    local -a cases=("1 0 125" "1 1 125" "1 0 2000" "1 1 2000")
    for count in 4 8 16 32 64; do
        cases+=("$count $((count / 2)) 2000" "$count $count 2000")
    done
    local repeats=3 periods=60
    if [[ $profile == smoke ]]; then
        cases=("1 1 125" "4 2 2000")
        repeats=1
        periods=3
    fi

    for ((repeat=0; repeat<repeats; ++repeat)); do
        for spec in "${cases[@]}"; do
            read -r count walls batch <<<"$spec"
            workers=$((count < 4 ? count : 4))
            for ((slot=0; slot<${#modes[@]}; ++slot)); do
                index=$(((3 * repeat + slot) % ${#modes[@]}))
                mode=${modes[index]}
                mask=$((index == 0 ? 0 : index - 1))
                binary=$benchmark/fleet_periodic
                file="commands/rep$((repeat + 1))-n$count-w$walls-k$batch-$mode.csv"
                printf '%s,%s,%s,%s,%s,%s,%s,%s\n' "$file" "$((repeat + 1))" \
                    "$count" "$workers" "$walls" "$batch" "$mode" "$periods" >>"$results/plan.csv"
                echo "Repeat $((repeat + 1))/$repeats, robots=$count, at wall=$walls, batch=$batch, $mode" >&2
                if [[ $mode == upstream ]]; then
                    binary=/bench/upstream-bin/fleet_periodic
                    upstream "$binary" \
                        "$count" "$workers" "$walls" "$batch" "$mask" "$periods" "$results/$file" \
                        >>"$results/fleet.log" 2>&1
                else
                    "$binary" "$count" "$workers" "$walls" "$batch" "$mask" "$periods" "$results/$file" \
                        >>"$results/fleet.log" 2>&1
                fi
            done
        done
    done
    python3 "$suite/tools/report_fleet_periodic.py" "$results" >"$results/summary.md"
}

load_ros /opt/ros/rolling/setup.bash
if [[ $action == baseline || $action == all ]]; then baseline; fi
if [[ $action == variants || $action == all ]]; then variants; fi
if [[ $action == run || $action == all ]]; then measure; fi
