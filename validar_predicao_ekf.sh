#!/usr/bin/env bash
# Compile and execute the regression against the installed MRPT, independently
# of the ROS graph. No package installation, bag writes, builds or git changes.
set -euo pipefail
if [[ "${ROS_DISTRO:-}" != lyrical ]]; then
    echo 'Carregue o ambiente do ROS 2 Lyrical primeiro.' >&2; exit 2
fi
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PKG="$WS/src/mrpt_ekf_slam_2d"
CFG="$WS/src/tcc_slam_bringup/config/mrpt/ekf_slam.ini"
for f in "$CFG" "$PKG/test/validar_predicao_inicial.cpp" "$PKG/include/mrpt_ekf_slam_2d/ekf_initial_prediction.hpp"; do
    [[ -f "$f" ]] || { echo "Arquivo ausente: $f" >&2; exit 2; }
done
TMP="$(mktemp -d -t tcc-ekf-regressao-XXXXXXXX)"
trap 'rm -rf -- "$TMP"' EXIT
cat > "$TMP/CMakeLists.txt" <<'CMAKE'
cmake_minimum_required(VERSION 3.16)
project(validar_predicao_ekf LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
find_package(mrpt_slam REQUIRED)
find_package(Eigen3 REQUIRED)
add_executable(regressao "${PKG}/test/validar_predicao_inicial.cpp")
target_include_directories(regressao PRIVATE "${PKG}/include")
target_link_libraries(regressao PRIVATE mrpt::mrpt_slam Eigen3::Eigen)
CMAKE
echo "Configuracao: $CFG"
sha256sum "$CFG"
cmake -S "$TMP" -B "$TMP/build" -DCMAKE_BUILD_TYPE=Release -DPKG="$PKG"
cmake --build "$TMP/build" -j2
"$TMP/build/regressao" "$CFG"
