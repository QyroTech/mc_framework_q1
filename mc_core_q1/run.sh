#!/usr/bin/env bash
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# ── 自动检测平台，选择合适的构建目录 ──
HOST_ARCH=$(uname -m)

if [[ "$HOST_ARCH" == "aarch64" || "$HOST_ARCH" == "arm64" ]]; then
  # ARM 平台：优先 build-aarch64，fallback build
  if [[ -d "${SCRIPT_DIR}/build-aarch64" ]]; then
    BUILD_DIR="${SCRIPT_DIR}/build-aarch64"
    echo "🔧 ARM platform detected (${HOST_ARCH}), using: build-aarch64"
  elif [[ -d "${SCRIPT_DIR}/build" ]]; then
    BUILD_DIR="${SCRIPT_DIR}/build"
    echo "🔧 ARM platform detected (${HOST_ARCH}), using native build: build"
  else
    echo "❌ No build directory found. Run ./build.sh --cross=aarch64 first."
    exit 1
  fi
elif [[ "$HOST_ARCH" == "x86_64" ]]; then
  # x86_64 平台：优先 build（native），fallback build-aarch64（交叉编译）
  if [[ -d "${SCRIPT_DIR}/build" ]]; then
    BUILD_DIR="${SCRIPT_DIR}/build"
    echo "🔧 x86_64 platform detected, using native build: build"
  elif [[ -d "${SCRIPT_DIR}/build-aarch64" ]]; then
    BUILD_DIR="${SCRIPT_DIR}/build-aarch64"
    echo "⚠️  x86_64 platform, no native build found, using cross-compiled: build-aarch64"
    echo "   (This binary is for ARM — it won't run locally unless you have qemu)"
  elif [[ -d "${SCRIPT_DIR}/build-cross" ]]; then
    BUILD_DIR="${SCRIPT_DIR}/build-cross"
    echo "⚠️  x86_64 platform, no native build found, using cross-compiled: build-cross"
  else
    echo "❌ No build directory found. Run ./build.sh first."
    exit 1
  fi
else
  # 未知平台：尝试 build
  if [[ -d "${SCRIPT_DIR}/build" ]]; then
    BUILD_DIR="${SCRIPT_DIR}/build"
    echo "🔧 Unknown platform '${HOST_ARCH}', using: build"
  else
    echo "❌ Unknown platform '${HOST_ARCH}' and no build/ directory found."
    exit 1
  fi
fi

# 解析 --robot 参数（必须在其他参数之前）
ROBOT_SERIES="Q"
REMAINING_ARGS=()
while [[ $# -gt 0 ]]; do
  case $1 in
    --robot=Q|--robot=q)
      ROBOT_SERIES="Q"
      shift
      ;;
    --robot=T|--robot=t)
      ROBOT_SERIES="T"
      shift
      ;;
    *)
      REMAINING_ARGS+=("$1")
      shift
      ;;
  esac
done

# Determine binary and config names based on robot series
if [[ "${ROBOT_SERIES}" == "T" ]]; then
  PROJECT_NAME="mc_core_t1"
  ROBOT_CONFIG="configs/robot_t1.yaml"
else
  PROJECT_NAME="mc_core_q1"
  ROBOT_CONFIG="configs/robot.yaml"
fi

BINARY="${BUILD_DIR}/${PROJECT_NAME}"
LIB_DIR="${BUILD_DIR}/lib"

if [[ ! -x "$BINARY" ]]; then
  echo "❌ Binary not found or not executable: $BINARY"
  echo "   Run ./build.sh --robot=${ROBOT_SERIES} first."
  exit 1
fi

# 设置库路径
LIB_PATHS=()

# 1. 主构建目录的 lib/
if [[ -d "$LIB_DIR" ]]; then
  LIB_PATHS+=("$LIB_DIR")
else
  echo "⚠️  lib/ not found in build directory. Missing shared libraries?"
  echo "   Run ./build.sh to collect dependencies."
  exit 1
fi

# 2. ROS2 workspace 构建目录（aimdk_msgs）
WORKSPACE_BUILD="${SCRIPT_DIR}/workspace/build/aimdk_msgs"
if [[ -d "$WORKSPACE_BUILD" ]]; then
  LIB_PATHS+=("$WORKSPACE_BUILD")
  echo "📚 ROS2 workspace: $WORKSPACE_BUILD (added)"
fi

# 3. ROS2 workspace 安装目录
WORKSPACE_INSTALL_LIB="${SCRIPT_DIR}/workspace/install/aimdk_msgs/lib"
if [[ -d "$WORKSPACE_INSTALL_LIB" ]]; then
  LIB_PATHS+=("$WORKSPACE_INSTALL_LIB")
  echo "📚 ROS2 install: $WORKSPACE_INSTALL_LIB (added)"
fi

# 4. ROS2 系统库（如果需要）
if [[ -d "/opt/ros/humble/lib" ]]; then
  LIB_PATHS+=("/opt/ros/humble/lib")
fi

# 合并所有路径
if [[ ${#LIB_PATHS[@]} -gt 0 ]]; then
  LIB_PATH_STR=$(IFS=:; echo "${LIB_PATHS[*]}")
  export LD_LIBRARY_PATH="${LIB_PATH_STR}:${LD_LIBRARY_PATH}"
  echo "📚 LD_LIBRARY_PATH updated with ${#LIB_PATHS[@]} paths"
fi

# 解析参数或使用默认配置
ARGS=()

# Check if user already passed --config
HAS_CONFIG=0
for arg in "${REMAINING_ARGS[@]}"; do
  if [[ "$arg" == "--config" ]]; then
    HAS_CONFIG=1
    break
  fi
done

# 判断第一个位置参数是否是配置文件路径（不以 -- 开头且文件存在）
POSITIONAL_CONFIG=""
if [[ $HAS_CONFIG -eq 0 && ${#REMAINING_ARGS[@]} -gt 0 && "${REMAINING_ARGS[0]}" != --* ]]; then
  CANDIDATE="${REMAINING_ARGS[0]}"
  # 将相对路径转为绝对路径
  if [[ "$CANDIDATE" != /* ]]; then
    CANDIDATE="${SCRIPT_DIR}/${CANDIDATE}"
  fi
  if [[ -f "$CANDIDATE" ]]; then
    POSITIONAL_CONFIG="$CANDIDATE"
  fi
fi

if [[ -n "$POSITIONAL_CONFIG" ]]; then
  # 用户通过位置参数传了配置文件，直接使用
  ARGS+=("${REMAINING_ARGS[@]}")
elif [[ $HAS_CONFIG -eq 0 ]]; then
  # 没有 --config 也没有位置参数配置文件：注入默认配置
  CONFIG="${SCRIPT_DIR}/${ROBOT_CONFIG}"
  if [[ ! -f "$CONFIG" ]]; then
    echo "❌ Default config not found: $CONFIG"
    echo "   Usage: $0 --robot=Q|T [--config <config.yaml>] [--action <action>]"
    exit 1
  fi
  ARGS+=("${REMAINING_ARGS[@]}")
  ARGS+=("--config" "$CONFIG")
else
  # 用户已传 --config
  ARGS+=("${REMAINING_ARGS[@]}")
fi

# ── CPU 绑核 ──
# 默认绑定 Core 4,5（实时控制线程专用）
# 可通过 --cpu 参数覆盖，如: ./run.sh config.yaml --action walk_run --cpu 2,3
CPU_AFFINITY="4-5"

for i in "${!ARGS[@]}"; do
  if [[ "${ARGS[$i]}" == "--cpu" ]]; then
    CPU_AFFINITY="${ARGS[$((i+1))]}"
    unset "ARGS[$i]" "ARGS[$((i+1))]"
    ARGS=("${ARGS[@]}")  # 重新索引
    break
  fi
done

# ── CPU 核心数校验: 超出部分取模 ──
NUM_CORES=$(nproc)
IFS='-' read -ra CPU_PARTS <<< "${CPU_AFFINITY}"
if [[ ${#CPU_PARTS[@]} -eq 2 ]]; then
  CPU_START=${CPU_PARTS[0]}
  CPU_END=${CPU_PARTS[1]}
  NORM_START=$((CPU_START % NUM_CORES))
  NORM_END=$((CPU_END % NUM_CORES))
  if [[ $NORM_START -ne $CPU_START || $NORM_END -ne $CPU_END ]]; then
    echo "⚠️  CPU affinity ${CPU_AFFINITY} exceeds core count (${NUM_CORES}), wrapping to ${NORM_START}-${NORM_END}"
    CPU_AFFINITY="${NORM_START}-${NORM_END}"
  fi
elif [[ ${#CPU_PARTS[@]} -eq 1 && "${CPU_PARTS[0]}" =~ ^[0-9]+$ ]]; then
  SINGLE_CPU=${CPU_PARTS[0]}
  NORM_CPU=$((SINGLE_CPU % NUM_CORES))
  if [[ $NORM_CPU -ne $SINGLE_CPU ]]; then
    echo "⚠️  CPU affinity ${SINGLE_CPU} exceeds core count (${NUM_CORES}), wrapping to ${NORM_CPU}"
    CPU_AFFINITY="${NORM_CPU}"
  fi
fi

echo "🚀 Starting: taskset -c ${CPU_AFFINITY} $BINARY ${ARGS[@]}"
exec taskset -c "${CPU_AFFINITY}" "$BINARY" "${ARGS[@]}"
