#!/usr/bin/env bash
project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
log_dir="$project_dir/database"
mkdir -p "$log_dir"
log_file="$log_dir/tegra_$(date +%F_%H-%M-%S).log"

printf 'Recording: %s\n' "$log_file"
trap 'printf "Finished: %s\n" "$log_file"' EXIT
timeout --foreground --signal=INT --kill-after=5s 180s tegrastats --interval 500 > "$log_file"
