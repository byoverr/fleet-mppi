# Reproduce the full MPPI benchmark

Use Docker on native Apple Silicon or Ubuntu x86-64. The benchmark pins Nav2 to the commit in [nav2-revision.txt](../nav2-revision.txt). Run from the Fleet MPPI repository root.

```bash
revision=$(cat benchmarks/nav2-footprint/nav2-revision.txt)
mkdir -p "$PWD/.mppi-full-run"
work=$(mktemp -d "$PWD/.mppi-full-run/run.XXXXXX")
mkdir -p "$work/upstream" "$work/results"
git init "$work/source"
git -C "$work/source" fetch --depth 1 https://github.com/ros-navigation/navigation2.git "$revision"
git -C "$work/source" archive FETCH_HEAD | tar -xf - -C "$work/upstream"

docker build --file nav2/Dockerfile --target workspace \
  --build-arg "NAV2_REVISION=$revision" --tag fleet-mppi-build-deps .
docker run --rm --network none \
  --mount "type=bind,source=$work/upstream,target=/input/upstream,readonly" \
  --mount "type=bind,source=$work/results,target=/results" \
  --mount "type=bind,source=$PWD,target=/suite,readonly" \
  --entrypoint bash fleet-mppi-build-deps \
  /suite/benchmarks/nav2-footprint/full_mppi_container.sh all full
```

The shortened `all smoke` invocation checks that all modes run. Use the full profile for comparisons. The full profile runs 5 CostCritic equivalence tests, the isolated critic benchmark and the scheduled full optimizer benchmark. Use `-e BUILD_JOBS=2` in the Docker command when memory is limited.

The runner builds stock and modified Nav2 in the same container and preserves the stock binaries and MPPI libraries for the interleaved runs. The dependency image is reusable. The container is removed when it exits. Results stay in the directory printed by `printf '%s\n' "$work/results"`. To recalculate the fleet summary, run `python3 tools/report_fleet_periodic.py "$work/results"`.
