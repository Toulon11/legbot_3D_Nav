#!/usr/bin/env bash
# Source this file from the workspace or any other directory.
legbot_workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
export PATH=/usr/bin:/bin
source /opt/ros/jazzy/setup.bash
if [[ -f "${legbot_workspace}/install/setup.bash" ]]; then
  source "${legbot_workspace}/install/setup.bash"
else
  source "${legbot_workspace}/install/local_setup.sh"
fi
export PATH="${legbot_workspace}/.venv-jazzy/bin:${PATH}"
export LEGBOT_DATA_DIR="${legbot_workspace}/data"
export ONNXRUNTIME_ROOT="${legbot_workspace}/third_party/onnxruntime"
# Compile updated CuPy kernels with the optional project-local CUDA compiler.
nvrtc_overlay="${legbot_workspace}/.deps/cuda_nvrtc/nvidia/cuda_nvrtc/lib"
if [[ -f "${nvrtc_overlay}/libnvrtc.so.12" ]]; then
  export LD_LIBRARY_PATH="${nvrtc_overlay}:${LD_LIBRARY_PATH:-}"
fi
cuda_headers="${legbot_workspace}/.deps/cuda_runtime/nvidia/cuda_runtime"
if [[ -z "${CUDA_PATH:-}" && -f "${cuda_headers}/include/cuda_fp16.h" ]]; then
  export CUDA_PATH="${cuda_headers}"
fi
# Use the project-local compatibility library when the system package is older.
diagnostic_overlay="${legbot_workspace}/.deps/diagnostic_updater_4.2.7/opt/ros/jazzy/lib"
if [[ -f "${diagnostic_overlay}/libdiagnostic_updater.so" ]]; then
  export LD_LIBRARY_PATH="${diagnostic_overlay}:${LD_LIBRARY_PATH:-}"
else
  diagnostic_version="$(dpkg-query -W -f='${Version}' ros-jazzy-diagnostic-updater 2>/dev/null || true)"
  if [[ -z "${diagnostic_version}" ]] || ! dpkg --compare-versions "${diagnostic_version}" ge 4.2.7; then
    echo "diagnostic_updater 4.2.7 or newer is required; install it or provide ${diagnostic_overlay}" >&2
    return 1 2>/dev/null || exit 1
  fi
fi
export LD_LIBRARY_PATH="${legbot_workspace}/third_party/onnxruntime/lib:${legbot_workspace}/third_party/libtorch/lib:${legbot_workspace}/third_party/pct/install/lib:${legbot_workspace}/third_party/Livox-SDK2/install/lib:${legbot_workspace}/third_party/unitree_sdk2/install/lib:${LD_LIBRARY_PATH:-}"
# SDK2 talks to the robot directly; keep ROS processes on the Fast DDS RMW.
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset diagnostic_overlay diagnostic_version nvrtc_overlay cuda_headers legbot_workspace
