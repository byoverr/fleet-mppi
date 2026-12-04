#!/usr/bin/env bash
# Remove only the two anonymous images recorded by the first Ryzen benchmark.
set -euo pipefail

docker_cmd=(docker)
if ! docker info >/dev/null 2>&1; then
    docker_cmd=(sudo docker)
fi
"${docker_cmd[@]}" info --format 'Docker engine: {{.Server.Version}}'

metadata="$(dirname "${BASH_SOURCE[0]}")/../nav2/runs/20261204T081152Z-x86_64-hAwG3D/environment.txt"
while read -r variant _ image; do
    if [[ ! $image =~ ^sha256:[a-f0-9]{64}$ ]]; then
        echo "Invalid recorded image ID: $image" >&2
        exit 1
    fi
    if ! tags=$("${docker_cmd[@]}" image inspect --format '{{range .RepoTags}}{{println .}}{{end}}' \
        "$image" 2>/dev/null); then
        echo "$variant image already absent: $image"
        continue
    fi
    attached=$("${docker_cmd[@]}" ps -aq --filter "ancestor=$image")
    if [[ -n $tags || -n $attached ]]; then
        echo "Skipped $variant image with a tag or container: $image" >&2
        continue
    fi
    "${docker_cmd[@]}" image rm --no-prune "$image"
done < <(awk '/^(Upstream|Patched) image: / {print}' "$metadata")
