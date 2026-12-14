#!/usr/bin/env bash
# configure_secret_store.sh - 部署 mc_core_q1 + 配置 secret_store
# 用途: 在运控板上检测硬件平台 (RK / Orin)，部署 mc_core_q1 并自动配置 secret_store
#       (复制 mc_core_q1 目录、修补 secret_store.yaml、持久化环境变量、按需重启服务)
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
#  平台检测
# ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

detect_platform() {
    # 1. uname -n 检测 hostname
    local hostname
    hostname=$(uname -n 2>/dev/null || echo "")
    case "$hostname" in
        *orin*|*jetson*|*tegra*|*soc1*)
            echo "orin"
            return
            ;;
        *rk*|*rockchip*|*soc0*)
            echo "rk"
            return
            ;;
    esac

    # 2. /proc/device-tree/model 检测 SoC 型号
    if [[ -f /proc/device-tree/model ]]; then
        local model
        model=$(tr -d '\0' < /proc/device-tree/model 2>/dev/null || echo "")
        if [[ "$model" == *"RK3576"* ]] || [[ "$model" == *"rk3576"* ]] || [[ "$model" == *"Rockchip"* ]]; then
            echo "rk"
            return
        elif [[ "$model" == *"Orin"* ]] || [[ "$model" == *"Jetson"* ]] || [[ "$model" == *"NVIDIA"* ]]; then
            echo "orin"
            return
        fi
    fi

    # 3. /etc/nv_tegra_release 检测 (Jetson 专用)
    if [[ -f /etc/nv_tegra_release ]]; then
        echo "orin"
        return
    fi

    # 4. dmesg 检测 SoC 信息
    if dmesg 2>/dev/null | grep -qi "rk3576\|rockchip"; then
        echo "rk"
        return
    elif dmesg 2>/dev/null | grep -qi "tegra\|orin\|jetson"; then
        echo "orin"
        return
    fi

    # 5. /proc/cpuinfo 检测
    if grep -qi "rockchip\|rk3576" /proc/cpuinfo 2>/dev/null; then
        echo "rk"
        return
    elif grep -qi "tegra\|nvidia" /proc/cpuinfo 2>/dev/null; then
        echo "orin"
        return
    fi

    echo "unknown"
}

# ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
#  YAML 修补函数
# ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

# 检查 YAML 列表中是否已存在指定条目
yaml_list_contains() {
    local file="$1"
    local key="$2"
    local value="$3"
    awk -v key="$key" -v val="$value" '
        $0 ~ "^  "key":" { found=1; next }
        found && /^  [a-z]/ { found=0 }
        found && $0 ~ "^[[:space:]]+- " {
            gsub(/^[[:space:]]+- /, "")
            gsub(/#.*/, "")
            gsub(/"/, "")
            gsub(/^[[:space:]]+|[[:space:]]+$/, "")
            if ($0 == val) { print "yes"; exit }
        }
    ' "$file"
}

# 在 YAML 列表末尾追加条目
yaml_list_append() {
    local file="$1"
    local key="$2"
    local value="$3"
    local comment="${4:-}"

    # 检查是否已存在
    if [[ "$(yaml_list_contains "$file" "$key" "$value")" == "yes" ]]; then
        echo "   ✓ 已存在: ${value}"
        return 0
    fi

    # 找到 key 所在行号，以及该列表最后一行的行号（使用 done 标志，避免 mawk END 块兼容问题）
    local insert_line
    insert_line=$(awk -v key="$key" '
        $0 ~ "^  "key":" { found=1; last=NR; next }
        found && /^  [a-z]/ { print last; done=1; exit }
        found && /^[ \t]+- / { last=NR }
        found && /^[^ \t]/ { print last; done=1; exit }
        END { if (found && !done) print last }
    ' "$file")

    if [[ -z "$insert_line" ]]; then
        echo "   ⚠️  未找到 YAML key: $key"
        return 1
    fi

    # 获取缩进参考 + 检测是否使用引号（根据最后一个条目行自动判断）
    local indent
    indent=$(awk -v n="$insert_line" 'NR == n { match($0, /^[ \t]*/); print substr($0, 1, RLENGTH); exit }' "$file")

    local uses_quotes
    uses_quotes=$(awk -v n="$insert_line" 'NR == n { print ($0 ~ /- "/) ? "yes" : "no"; exit }' "$file")

    local new_entry
    if [[ "$uses_quotes" == "yes" ]]; then
        new_entry="${indent}- \"${value}\""
    else
        new_entry="${indent}- ${value}"
    fi
    if [[ -n "$comment" ]]; then
        new_entry="${new_entry}  # ${comment}"
    fi

    # 使用 awk 插入行（比 sed 更可靠，避免转义问题）
    awk -v line="$insert_line" -v text="$new_entry" '
        NR == line { print; print text; next }
        { print }
    ' "$file" > "${file}.tmp" && mv "${file}.tmp" "$file"
    echo "   ✓ 已添加: ${value}"
}

# 在 YAML mapping 区块中添加 key: value 对
yaml_mapping_add() {
    local file="$1"
    local section="$2"
    local mkey="$3"
    local mvalue="$4"

    # 检查 key 是否已存在
    if grep -qF "\"${mkey}\":" "$file" 2>/dev/null; then
        echo "   ✓ 已存在: ${mkey}"
        return 0
    fi

    # 找到 section 所在行号，以及该 mapping 最后一行的行号（使用 done 标志，避免 mawk END 块兼容问题）
    local insert_line
    insert_line=$(awk -v sec="$section" '
        $0 ~ "^  "sec":" { found=1; last=NR; next }
        found && /^  [a-z]/ { print last; done=1; exit }
        found && /^[ \t]+"/ { last=NR }
        found && /^[^ \t]/ { print last; done=1; exit }
        END { if (found && !done) print last }
    ' "$file")

    if [[ -z "$insert_line" ]]; then
        echo "   ⚠️  YAML section '$section' 不存在，追加到文件末尾"
        echo "" >> "$file"
        echo "  ${section}:" >> "$file"
        echo "    \"${mkey}\": \"${mvalue}\"" >> "$file"
        echo "   ✓ 已添加: ${mkey} → ${mvalue}"
        return 0
    fi

    local new_entry="    \"${mkey}\": \"${mvalue}\""
    awk -v line="$insert_line" -v text="$new_entry" '
        NR == line { print; print text; next }
        { print }
    ' "$file" > "${file}.tmp" && mv "${file}.tmp" "$file"
    echo "   ✓ 已添加: ${mkey} → ${mvalue}"
}

# ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
#  环境变量持久化
# ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

setup_env_persistent() {
    local env_file="/etc/profile.d/mc_core_q1.sh"
    local env_line='export EM_APP_NAME=mc_core_q1'

    # 检查是否已存在
    if [[ -f "$env_file" ]] && grep -qF "EM_APP_NAME=mc_core_q1" "$env_file" 2>/dev/null; then
        echo "   ✓ EM_APP_NAME 已配置 (${env_file})"
        return 0
    fi

    # 写入 /etc/profile.d/ (登录 shell 自动 source，重启后依然生效)
    echo '# mc_core_q1 secret_store 认证 (由 configure_secret_store.sh 自动生成)' | sudo tee "$env_file" > /dev/null
    echo "$env_line" | sudo tee -a "$env_file" > /dev/null
    sudo chmod 644 "$env_file"
    echo "   ✓ 已写入 ${env_file}"

    # 当前 shell 也立即生效
    export EM_APP_NAME=mc_core_q1
    echo "   ✓ 当前 shell 已生效: EM_APP_NAME=mc_core_q1"
}

# ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
#  mc_core_q1 目录部署
# ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

# ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
#  配置常量
# ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

MC_CORE_Q1_BINARY="/robot/software/mc_core_q1/build-aarch64/mc_core_q1"
MC_CORE_Q1_MODULE="mc_core_q1"
MC_CORE_Q1_BUNDLE_DIR="/robot/software/mc_core_q1/build-aarch64/configs_encrypted/rl"
SECRET_STORE_YAML="/robot/software/secret_store/cfg/secret_store.yaml"

# 探测 mc_core_q1 源目录（支持两种部署布局）
#   布局 A: 脚本在 <root>/mc_core_q1/scripts/  → source = <root>/mc_core_q1
#   布局 B: 脚本在 <root>/scripts/ (deploy 目录) → source = <root>/mc_core_q1
_find_mc_core_source() {
    local parent
    parent="$(cd "${SCRIPT_DIR}/.." && pwd)"

    # 布局 A: 脚本自身在 mc_core_q1/scripts/，parent 就是 mc_core_q1 目录
    if [[ -f "${parent}/build-aarch64/mc_core_q1" ]]; then
        echo "${parent}"
        return 0
    fi

    # 布局 B: 脚本在顶层 scripts/，mc_core_q1 是 parent 的子目录
    if [[ -f "${parent}/mc_core_q1/build-aarch64/mc_core_q1" ]]; then
        echo "${parent}/mc_core_q1"
        return 0
    fi

    return 1
}

# 将 mc_core_q1 复制到 /robot/software/mc_core_q1/
# 幂等：已在目标位置或目标已存在则跳过
deploy_mc_core_q1() {
    local source_dir
    if ! source_dir="$(_find_mc_core_source)"; then
        echo "   ⚠️  找不到 mc_core_q1 可执行文件，跳过复制"
        echo "      (已搜索: ${SCRIPT_DIR}/../ 和 ${SCRIPT_DIR}/../mc_core_q1/)"
        return 1
    fi

    local dest_dir="/robot/software/mc_core_q1"

    # 已在目标位置 → 无需复制
    if [[ "${source_dir}" == "${dest_dir}" ]]; then
        echo "   ✓ mc_core_q1 已在目标位置 (${dest_dir})"
        return 0
    fi

    # 目标已存在同名可执行文件 → 跳过（幂等）
    if [[ -f "${dest_dir}/build-aarch64/mc_core_q1" ]]; then
        echo "   ✓ mc_core_q1 已存在于 ${dest_dir}，跳过复制"
        return 0
    fi

    echo "   复制 ${source_dir} → ${dest_dir} ..."
    mkdir -p "${dest_dir}"
    cp -r "${source_dir}/build-aarch64" "${dest_dir}/"
    [[ -f "${source_dir}/run.sh" ]] && cp "${source_dir}/run.sh" "${dest_dir}/"
    if [[ -d "${source_dir}/scripts" ]]; then
        mkdir -p "${dest_dir}/scripts"
        cp "${source_dir}/scripts/configure_secret_store.sh" "${dest_dir}/scripts/" 2>/dev/null || true
    fi
    echo "   ✓ mc_core_q1 已复制到 ${dest_dir}"
    return 0
}

# 检查 secret_store.yaml 中 mc_core_q1 是否已完整配置
# 返回 0 = 已配置（无需修改），1 = 未配置或缺项
check_already_configured() {
    local yaml_file="$1"
    local platform="$2"

    [[ ! -f "$yaml_file" ]] && return 1

    # 检查 1: registered_module_names 包含 mc_core_q1
    if [[ "$(yaml_list_contains "$yaml_file" "registered_module_names" "$MC_CORE_Q1_MODULE")" != "yes" ]]; then
        return 1
    fi

    # 检查 2: exe_mapping 包含标准路径
    if ! grep -qF "\"${MC_CORE_Q1_BINARY}\":" "$yaml_file" 2>/dev/null; then
        return 1
    fi

    # 检查 3: dynamic_loading_allowed_dirs 包含 bundle 路径
    if [[ "$(yaml_list_contains "$yaml_file" "dynamic_loading_allowed_dirs" "$MC_CORE_Q1_BUNDLE_DIR")" != "yes" ]]; then
        return 1
    fi

    # 检查 4: Orin 还需要 overlayfs 路径
    if [[ "$platform" == "orin" ]]; then
        if ! grep -qF "\"/media/newroot${MC_CORE_Q1_BINARY}\":" "$yaml_file" 2>/dev/null; then
            return 1
        fi
        if [[ "$(yaml_list_contains "$yaml_file" "dynamic_loading_allowed_dirs" "/media/newroot${MC_CORE_Q1_BUNDLE_DIR}")" != "yes" ]]; then
            return 1
        fi
    fi

    return 0
}

# 检查环境变量是否已持久化
check_env_already_set() {
    local env_file="/etc/profile.d/mc_core_q1.sh"
    [[ -f "$env_file" ]] && grep -qF "EM_APP_NAME=mc_core_q1" "$env_file" 2>/dev/null
}

patch_secret_store() {
    local platform="$1"
    local yaml_file="${2:-$SECRET_STORE_YAML}"

    if [[ ! -f "$yaml_file" ]]; then
        echo "❌ secret_store.yaml 不存在: $yaml_file"
        return 1
    fi

    echo "🔧 检查 secret_store.yaml: $yaml_file"
    echo "   平台: $platform"
    echo ""

    # ── 预检查：是否已经完整配置 ──
    if check_already_configured "$yaml_file" "$platform"; then
        echo "   ✅ mc_core_q1 已完整配置，无需修改"
        echo "   ⏭️  跳过备份和修补"
        return 0
    fi

    echo "   检测到缺项，开始修补 ..."
    echo ""

    # 备份原文件（仅在需要修改时）
    local backup="${yaml_file}.bak.$(date +%Y%m%d%H%M%S)"
    cp "$yaml_file" "$backup"
    echo "   ✓ 已备份 → $backup"
    echo ""

    # ── 1. 添加 registered_module_names ──
    echo "   [1/3] 注册模块名 (registered_module_names)"
    yaml_list_append "$yaml_file" "registered_module_names" "$MC_CORE_Q1_MODULE" "mc_core_q1 底层运控"

    echo ""

    # ── 2. 添加 dynamic_loading_allowed_dirs ──
    echo "   [2/3] 添加 bundle 路径白名单 (dynamic_loading_allowed_dirs)"
    yaml_list_append "$yaml_file" "dynamic_loading_allowed_dirs" \
        "$MC_CORE_Q1_BUNDLE_DIR" "mc_core_q1 RL bundle"

    if [[ "$platform" == "orin" ]]; then
        yaml_list_append "$yaml_file" "dynamic_loading_allowed_dirs" \
            "/media/newroot${MC_CORE_Q1_BUNDLE_DIR}" "mc_core_q1 RL bundle (overlayfs)"
    fi

    echo ""

    # ── 3. 添加 exe_mapping ──
    echo "   [3/3] 添加 exe_mapping"

    # 通用路径 (RK 和 Orin 都需要)
    yaml_mapping_add "$yaml_file" "exe_mapping" \
        "$MC_CORE_Q1_BINARY" "$MC_CORE_Q1_MODULE"

    # Orin 需要额外的 overlayfs (/media/newroot) 路径
    if [[ "$platform" == "orin" ]]; then
        yaml_mapping_add "$yaml_file" "exe_mapping" \
            "/media/newroot${MC_CORE_Q1_BINARY}" "$MC_CORE_Q1_MODULE"
    fi

    echo ""
    echo "✅ secret_store.yaml 修补完成"
    return 1  # 返回 1 表示"做了修改"，调用方可据此决定是否重启
}

# ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
#  主流程
# ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

main() {
    local force_platform=""
    local yaml_file="$SECRET_STORE_YAML"

    while [[ $# -gt 0 ]]; do
        case "$1" in
            --platform)
                force_platform="$2"
                shift 2
                ;;
            --yaml)
                yaml_file="$2"
                shift 2
                ;;
            --help|-h)
                echo "Usage: $0 [OPTIONS]"
                echo ""
                echo "自动检测平台，并为 mc_core_q1 配置 secret_store.yaml"
                echo ""
                echo "Options:"
                echo "  --platform <rk|orin>  强制指定平台 (跳过自动检测)"
                echo "  --yaml <path>         指定 secret_store.yaml 路径 (默认: $SECRET_STORE_YAML)"
                echo "  -h, --help            显示帮助"
                echo ""
                echo "Examples:"
                echo "  $0                              # 自动检测平台"
                echo "  $0 --platform rk                # 强制指定 RK"
                echo "  $0 --platform orin              # 强制指定 Orin"
                echo "  $0 --yaml /tmp/secret_store.yaml  # 指定配置文件路径"
                exit 0
                ;;
            *)
                echo "⚠️  未知参数: $1"
                shift
                ;;
        esac
    done

    echo ""
    echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
    echo "  mc_core_q1 部署配置 (secret_store)"
    echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
    echo ""

    # 检测平台
    local platform
    if [[ -n "$force_platform" ]]; then
        platform="$force_platform"
        echo "📋 使用指定平台: $platform"
    else
        platform=$(detect_platform)
        if [[ "$platform" == "unknown" ]]; then
            echo "⚠️  无法自动检测平台，请手动指定:"
            echo "   $0 --platform rk 
            echo "   $0 --platform orin
            exit 1
        fi
        echo "🔍 检测到平台: $platform"
    fi

    # 部署 mc_core_q1 目录
    echo ""
    echo "── 部署 mc_core_q1 ──"
    deploy_mc_core_q1

    # 修补 secret_store
    echo ""
    echo "── secret_store 配置 ──"
    local yaml_changed=false
    if patch_secret_store "$platform" "$yaml_file"; then
        yaml_changed=false  # 返回 0 = 无需修改
    else
        yaml_changed=true   # 返回 1 = 做了修改
    fi

    # 持久化环境变量
    echo ""
    echo "── 环境变量 ──"
    local env_changed=false
    if check_env_already_set; then
        echo "   ✓ EM_APP_NAME 已配置 (/etc/profile.d/mc_core_q1.sh)"
    else
        setup_env_persistent
        env_changed=true
    fi

    # 仅在配置有变更时才重启 secret_store
    echo ""
    echo "── secret_store 服务 ──"
    if [[ "$yaml_changed" == "true" ]]; then
        echo "🔄 配置有变更，正在重启 secret_store ..."
        if systemctl is-active --quiet secret_store 2>/dev/null; then
            sudo systemctl restart secret_store
        else
            sudo systemctl start secret_store
        fi
        sleep 1
        if systemctl is-active --quiet secret_store; then
            echo "✅ secret_store 重启成功"
        else
            echo "❌ secret_store 状态异常，请检查:"
            echo "   sudo journalctl -u secret_store --no-pager -n 30"
            exit 1
        fi
    else
        echo "⏭️  配置无变更，跳过重启"
    fi

    # 后续步骤提示
    echo ""
    echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
    echo "  部署完成"
    echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
    echo ""
    echo "1. 给设备断电，再重新上电启动（使配置完全生效）"
    echo ""
    echo "2. 启动 mc_core_q1:"
    echo "   cd /robot/software/mc_core_q1"
    echo "   ./run.sh --config build-aarch64/configs_encrypted/robot.yaml --action wait"
    echo ""
}

# 如果直接运行此脚本（非 source），执行 main
if [[ "${BASH_SOURCE[0]}" == "${0}" ]]; then
    main "$@"
fi
