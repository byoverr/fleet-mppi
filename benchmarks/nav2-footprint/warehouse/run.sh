#!/usr/bin/env bash
# Run in the full MPPI container after the baseline and variants build stages.
set -euo pipefail

results=${FLEET_RESULTS_DIR:-/results}
profile=${1:-full}
if [[ ! $profile =~ ^(full|smoke)$ ]]; then
    echo "Usage: warehouse/run.sh [full|smoke]" >&2
    exit 2
fi
export FLEET_WAREHOUSE_DIR="$results" RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export OMP_NUM_THREADS=1 OMP_THREAD_LIMIT=1 ROS_LOG_DIR=/tmp/fleet-mppi-warehouse-ros
# The ROS setup scripts read unset shell variables.
set +u
source /bench/install/setup.bash
set -u

upstream() {
    AMENT_PREFIX_PATH="/bench/upstream-mppi:${AMENT_PREFIX_PATH:-}" \
        LD_LIBRARY_PATH="/bench/upstream-mppi/lib:${LD_LIBRARY_PATH:-}" "$@"
}

case_dir=$results/$profile
mkdir -p "$case_dir/commands"
{
    uname -smr
    cat /etc/os-release
    printf 'Revision: %s\n' "$(cat /suite/benchmarks/nav2-footprint/nav2-revision.txt)"
    printf 'Routes (x, y, positive axis, clearance cells)\n'
    cat "$results/warehouse-routes.txt"
    upstream ldd /bench/upstream-bin/fleet_periodic | grep mppi
} >"$case_dir/environment.txt"
printf 'file,repeat,robots,workers,walls,batch,mode,periods\n' >"$case_dir/plan.csv"
modes=(upstream patched_off aabb full_mask)
cases=("1 1 125" "1 1 2000" "16 8 2000" "16 16 2000" "32 16 2000" "32 32 2000")
repeats=3
periods=60
if [[ $profile == smoke ]]; then
    cases=("1 0 125" "1 1 125" "4 2 2000")
    repeats=1
    periods=3
fi
binary=/bench/build/nav2_mppi_controller/fleet_benchmark/fleet_periodic
for ((repeat=0; repeat<repeats; ++repeat)); do
    for spec in "${cases[@]}"; do
        read -r count near batch <<<"$spec"
        workers=$((count < 4 ? count : 4))
        for ((slot=0; slot<${#modes[@]}; ++slot)); do
            mode=${modes[(repeat + slot) % ${#modes[@]}]}
            file="commands/rep$((repeat + 1))-n$count-near$near-k$batch-$mode.csv"
            printf '%s,%s,%s,%s,%s,%s,%s,%s\n' "$file" "$((repeat + 1))" \
                "$count" "$workers" "$near" "$batch" "$mode" "$periods" >>"$case_dir/plan.csv"
            echo "Repeat $((repeat + 1))/$repeats, robots=$count, near shelves=$near, batch=$batch, $mode" >&2
            args=("$count" "$workers" "$near" "$batch")
            case "$mode" in
                upstream)
                    upstream /bench/upstream-bin/fleet_periodic "${args[@]}" \
                        0 "$periods" "$case_dir/$file" >>"$case_dir/fleet.log" 2>&1 ;;
                patched_off) "$binary" "${args[@]}" 0 "$periods" "$case_dir/$file" >>"$case_dir/fleet.log" 2>&1 ;;
                aabb) "$binary" "${args[@]}" 2 "$periods" "$case_dir/$file" >>"$case_dir/fleet.log" 2>&1 ;;
                full_mask) "$binary" "${args[@]}" 1 "$periods" "$case_dir/$file" >>"$case_dir/fleet.log" 2>&1 ;;
            esac
        done
    done
done
python3 /suite/tools/report_fleet_periodic.py "$case_dir" |
    sed 's/| At wall |/| Near shelves |/' >"$case_dir/summary.md"
