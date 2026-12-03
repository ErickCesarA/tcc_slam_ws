#!/usr/bin/env bash
set -eo pipefail
HERE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WS="${TCC_WS:-$(dirname -- "$HERE")}"
source /opt/ros/lyrical/setup.bash
source "$WS/install/setup.bash"
export ROS_DOMAIN_ID="${VALIDACAO_ROS_DOMAIN_ID:-74}"
export PYTHONUNBUFFERED=1
exec python3 "$HERE/executar_validacao.py" --workspace "$WS" "$@"
