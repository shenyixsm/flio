#!/usr/bin/env bash

# Start the Livox MID360 driver, wait for it to come up, and then start
# FAST-LIO mapping. The ros2 processes are put into separate sessions so
# Ctrl+C is handled by this script and can save the map before shutdown.

# ROS/colcon setup scripts reference optional variables that may be unset.
# Load those environments before enabling nounset below.
set -Eeo pipefail

readonly WORKSPACE_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
readonly ROS_SETUP="/opt/ros/humble/setup.bash"
readonly UV_ACTIVATE="${WORKSPACE_DIR}/.venv/bin/activate"
readonly LIVOX_SETUP="${WORKSPACE_DIR}/livox_ros/install/setup.bash"
readonly MAPPING_SETUP="${WORKSPACE_DIR}/flio_mapping/install/setup.bash"
readonly MAPPING_WORKSPACE="${WORKSPACE_DIR}/flio_mapping"
readonly MAP_DIR="${WORKSPACE_DIR}/maps"
readonly MAP_BASE_PATH="${MAP_DIR}/mid360_map.pcd"
readonly LATEST_MAP_MANIFEST="${MAP_DIR}/latest_map.env"
readonly PCD2PGM_CONFIG="${MAPPING_WORKSPACE}/src/pcd2pgm/config/pcd2pgm.yaml"
readonly BAG_DIR="${WORKSPACE_DIR}/bags"
readonly DEFAULT_STARTUP_DELAY=5
readonly MAP_SAVE_TIMEOUT="${MAP_SAVE_TIMEOUT:-60}"
readonly CLEAN_MAP_TIMEOUT="${CLEAN_MAP_TIMEOUT:-300}"
readonly MAP_SAVER_TIMEOUT="${MAP_SAVER_TIMEOUT:-120}"
readonly PGM_SAVE_TIMEOUT="${PGM_SAVE_TIMEOUT:-180}"
readonly PGM_READY_TIMEOUT="${PGM_READY_TIMEOUT:-${PGM_SAVE_TIMEOUT}}"
readonly PGM_MAP_TOPIC="${PGM_MAP_TOPIC:-/pcd2pgm_map}"
readonly STATE_POLL_INTERVAL="${STATE_POLL_INTERVAL:-0.2}"
readonly CALLBACK_RATE_HZ="${CALLBACK_RATE_HZ:-1}"
readonly CALLBACK_DURATION="${CALLBACK_DURATION:-10}"
readonly CALLBACK_TOPIC="${CALLBACK_TOPIC:-/mapping_complete}"
readonly CALLBACK_MESSAGE="${CALLBACK_MESSAGE:-mapping_complete}"

STARTUP_DELAY="${LIVOX_STARTUP_DELAY:-${DEFAULT_STARTUP_DELAY}}"
RECORD_BAG="${RECORD_BAG:-0}"
AVOID_CPU_CORES="${AVOID_CPU_CORES-2,3}"
CLEAN_MAP=0
PGM=0
CALLBACK=0
DRIVER_PID=""
MAPPING_PID=""
BAG_PID=""
CLEANER_PID=""
PCD2PGM_PID=""
MAP_FILE_PATH=""
CLEANED_MAP_PATH=""
PGM_PREFIX=""
BAG_PATH=""
CLEANER_LOG_PATH=""
PCD2PGM_LOG_PATH=""
CLEANING_UP=0

usage() {
    cat <<'EOF'
用法：
  ./run_mapping.sh [选项]

选项：
  --record-bag            同时录制 /livox/lidar 和 /livox/imu
  --clean-map             地图保存后启动 map_cleaner，输出 *_cleaned.pcd
  --pgm                   使用 PCD 生成 OccupancyGrid，并保存 PGM/YAML
  --callback              完成后周期发布 /mapping_complete 通知
  --no-record-bag         显式关闭 rosbag 录制（默认）
  --avoid-cpu-cores CORES 建图和 Livox 进程避开指定逻辑 CPU 核，默认 2,3

环境变量：
  LIVOX_STARTUP_DELAY=5   Livox 启动后等待的秒数（默认 5）
  MAP_SAVE_TIMEOUT=60      Ctrl+C 时等待地图保存的最长秒数（默认 60）
  CLEAN_MAP_TIMEOUT=300    等待 map_cleaner 的最长秒数（默认 300）
  MAP_SAVER_TIMEOUT=120    map_saver 等待 OccupancyGrid 的最长秒数（默认 120）
  PGM_SAVE_TIMEOUT=180     等待 map_saver_cli 进程的最长秒数（默认 180）
  PGM_READY_TIMEOUT=180    等待 pcd2pgm 完成栅格计算的最长秒数（默认同 PGM_SAVE_TIMEOUT）
  PGM_MAP_TOPIC=/pcd2pgm_map
                          PGM 转换期间使用的临时地图话题
  STATE_POLL_INTERVAL=0.2 后处理状态轮询间隔（秒）
  CALLBACK_RATE_HZ=1       完成通知发布频率（默认 1 Hz）
  CALLBACK_DURATION=30     完成通知持续时间（默认 30 秒）
  CALLBACK_TOPIC=/mapping_complete
                          完成通知话题名
  CALLBACK_MESSAGE=mapping_complete
                          std_msgs/msg/String 的 data 内容
  RECORD_BAG=1             等价于 --record-bag
  AVOID_CPU_CORES=2,3      建图进程避开的逻辑 CPU 核；留空可关闭避让

程序启动后，在本窗口按 Ctrl+C 会先调用 /map_save 保存
本次运行分配的序号地图，再停止建图和 Livox 驱动，最后执行上述可选处理。
EOF
}

die() {
    echo "[run_mapping] 错误：$*" >&2
    exit 1
}

while (( $# > 0 )); do
    case "$1" in
        --record-bag)
            RECORD_BAG=1
            ;;
        --no-record-bag)
            RECORD_BAG=0
            ;;
        --avoid-cpu-cores)
            (( $# >= 2 )) || die "--avoid-cpu-cores 需要一个 CPU 列表。"
            AVOID_CPU_CORES="$2"
            shift
            ;;
        --avoid-cpu-cores=*)
            AVOID_CPU_CORES="${1#*=}"
            ;;
        --clean-map)
            CLEAN_MAP=1
            ;;
        --pgm)
            PGM=1
            ;;
        --callback)
            CALLBACK=1
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            die "未知选项：$1；请使用 --help 查看可用选项。"
            ;;
    esac
    shift
done

case "${RECORD_BAG,,}" in
    1|true|yes|on)
        RECORD_BAG=1
        ;;
    0|false|no|off|"")
        RECORD_BAG=0
        ;;
    *)
        die "RECORD_BAG 必须是 0/1、true/false 或 yes/no。"
        ;;
esac

[[ "$STARTUP_DELAY" =~ ^[0-9]+$ ]] || die "LIVOX_STARTUP_DELAY 必须是非负整数。"
if [[ -n "$AVOID_CPU_CORES" && ! "$AVOID_CPU_CORES" =~ ^[[:space:]]*[0-9]+([[:space:]]*([,-])[[:space:]]*[0-9]+)*[[:space:]]*$ ]]; then
    die "AVOID_CPU_CORES 必须是 CPU 编号列表，例如 2、2,3 或 2-3；留空可关闭避让。"
fi
[[ "$MAP_SAVE_TIMEOUT" =~ ^[1-9][0-9]*$ ]] || die "MAP_SAVE_TIMEOUT 必须是正整数。"
[[ "$CLEAN_MAP_TIMEOUT" =~ ^[1-9][0-9]*$ ]] || die "CLEAN_MAP_TIMEOUT 必须是正整数。"
[[ "$MAP_SAVER_TIMEOUT" =~ ^[1-9][0-9]*([.][0-9]+)?$ ]] || \
    die "MAP_SAVER_TIMEOUT 必须是正数。"
[[ "$PGM_SAVE_TIMEOUT" =~ ^[1-9][0-9]*$ ]] || die "PGM_SAVE_TIMEOUT 必须是正整数。"
[[ "$PGM_READY_TIMEOUT" =~ ^[1-9][0-9]*$ ]] || die "PGM_READY_TIMEOUT 必须是正整数。"
[[ "$CALLBACK_DURATION" =~ ^[1-9][0-9]*$ ]] || die "CALLBACK_DURATION 必须是正整数。"
[[ "$CALLBACK_RATE_HZ" =~ ^[1-9][0-9]*([.][0-9]+)?$ ]] || \
    die "CALLBACK_RATE_HZ 必须是正数。"
[[ -n "$CALLBACK_TOPIC" ]] || die "CALLBACK_TOPIC 不能为空。"
[[ -n "$PGM_MAP_TOPIC" ]] || die "PGM_MAP_TOPIC 不能为空。"
[[ "$STATE_POLL_INTERVAL" =~ ^[0-9]+([.][0-9]+)?$ ]] || \
    die "STATE_POLL_INTERVAL 必须是非负数。"
[[ "$CALLBACK_MESSAGE" != *"'"* ]] || \
    die "CALLBACK_MESSAGE 不能包含单引号。"

[[ -f "$ROS_SETUP" ]] || die "找不到 ROS 2 环境：$ROS_SETUP"
[[ -f "$UV_ACTIVATE" ]] || die "找不到 uv 虚拟环境：$UV_ACTIVATE"
[[ -f "$LIVOX_SETUP" ]] || die "找不到 Livox workspace：$LIVOX_SETUP"
[[ -f "$MAPPING_SETUP" ]] || die "找不到建图 workspace：$MAPPING_SETUP"
[[ -d "$MAPPING_WORKSPACE" ]] || die "找不到建图工程：$MAPPING_WORKSPACE"
[[ "$WORKSPACE_DIR" == "/nav" ]] || die "请在 Docker 的 /nav 工作目录中运行此脚本（当前：$WORKSPACE_DIR）。"
[[ -d /nav && -w /nav ]] || die "/nav 不存在或不可写，无法保存地图。"
command -v setsid >/dev/null 2>&1 || die "当前环境中找不到 setsid，无法隔离两个 ROS 进程的信号。"
command -v timeout >/dev/null 2>&1 || die "当前环境中找不到 timeout，无法限制地图保存等待时间。"

if (( PGM == 1 )); then
    [[ -f "$PCD2PGM_CONFIG" ]] || die "找不到 pcd2pgm 参数文件：$PCD2PGM_CONFIG"
fi

cd -- "$WORKSPACE_DIR"

path_exists() {
    [[ -e "$1" || -L "$1" ]]
}

next_map_path() {
    local candidate="$MAP_BASE_PATH"
    local index=1

    if ! path_exists "$candidate"; then
        printf '%s\n' "$candidate"
        return 0
    fi

    while :; do
        candidate="${MAP_DIR}/mid360_map_${index}.pcd"
        if ! path_exists "$candidate"; then
            printf '%s\n' "$candidate"
            return 0
        fi
        index=$((index + 1))
    done
}

next_bag_path() {
    local base="${BAG_DIR}/mid360_$(date +%Y%m%d_%H%M%S)"
    local candidate="$base"
    local index=1

    while path_exists "$candidate"; do
        candidate="${base}_${index}"
        index=$((index + 1))
    done
    printf '%s\n' "$candidate"
}

cleaned_map_path() {
    local raw_path="$1"
    printf '%s\n' "${raw_path%.pcd}_cleaned.pcd"
}

# Source order matters: ROS first, then the uv environment, then Livox, and
# finally fast_lio_map.  The mapping workspace was built against Livox and
# therefore needs Livox's environment to remain in the shell.
source "$ROS_SETUP"
source "$UV_ACTIVATE"
source "$LIVOX_SETUP"
source "$MAPPING_SETUP"

# Older isolated-install workspaces may have a top-level setup.bash generated
# before map_cleaner/pcd2pgm were added. Source their package-local setup files
# as a compatibility fallback so the package index is refreshed for this run.
for package_name in map_cleaner pcd2pgm; do
    package_setup="${MAPPING_WORKSPACE}/install/${package_name}/share/${package_name}/local_setup.bash"
    if [[ -f "$package_setup" ]]; then
        source "$package_setup"
    fi
done

command -v ros2 >/dev/null 2>&1 || die "加载 ROS 2 workspace 后仍找不到 ros2。"

# Keep strict variable checking for the rest of this script, but not while
# sourcing ROS/uv workspace setup files above.
set -u

require_ros_package() {
    local package_name="$1"
    local package_prefix

    if ! package_prefix="$(ros2 pkg prefix "$package_name" 2>&1)"; then
        die "找不到 ROS 2 包 ${package_name}。请先在 /nav/flio_mapping 构建并 source install/setup.bash；原始错误：${package_prefix}"
    fi
    echo "[run_mapping] 已发现 ROS 2 包：${package_name} -> ${package_prefix}"
}

# Fail before starting the sensor if a requested post-processing package is
# absent. This avoids completing a long mapping run only to fail at Ctrl+C.
if (( CLEAN_MAP == 1 )); then
    require_ros_package map_cleaner
fi
if (( PGM == 1 )); then
    require_ros_package pcd2pgm
    require_ros_package nav2_map_server
fi

require_ros_package fast_lio_map
MAPPING_PREFIX="$(ros2 pkg prefix fast_lio_map)"
CPU_AFFINITY_WRAPPER="${MAPPING_PREFIX}/lib/fast_lio_map/cpu_affinity_wrapper.py"
[[ -x "$CPU_AFFINITY_WRAPPER" ]] || \
    die "找不到 CPU affinity 包装器：$CPU_AFFINITY_WRAPPER；请重新构建 flio_mapping。"
CPU_AFFINITY_COMMAND=(
    env
    "CPU_AFFINITY_AVOID_CORES=${AVOID_CPU_CORES}"
    "$CPU_AFFINITY_WRAPPER"
)

is_alive() {
    local pid="${1:-}"
    local state

    [[ -n "$pid" ]] || return 1
    kill -0 "$pid" 2>/dev/null || return 1

    # A child which has exited but has not been reaped is a zombie; it should
    # not be treated as a running ros2 launch process.
    state="$(ps -o stat= -p "$pid" 2>/dev/null | tr -d '[:space:]' || true)"
    [[ -n "$state" && "$state" != Z* ]]
}

send_signal() {
    local pid="$1"
    local signal_name="$2"
    local pgid=""

    is_alive "$pid" || return 0
    pgid="$(ps -o pgid= -p "$pid" 2>/dev/null | tr -d '[:space:]' || true)"

    # setsid makes the launch process the leader of a private process group.
    # Signalling the group also reaches the node processes created by ros2
    # launch. Fall back to the launch process itself if that lookup changes.
    if [[ "$pgid" == "$pid" ]]; then
        kill -"$signal_name" -- "-$pid" 2>/dev/null || true
    else
        kill -"$signal_name" "$pid" 2>/dev/null || true
    fi
}

wait_until_stopped() {
    local pid="$1"
    local seconds="$2"
    local deadline=$((SECONDS + seconds))

    while is_alive "$pid"; do
        if (( SECONDS >= deadline )); then
            return 1
        fi
        sleep 0.1
    done
    return 0
}

reap() {
    local pid="${1:-}"
    [[ -n "$pid" ]] || return 0
    wait "$pid" 2>/dev/null || true
}

print_log_tail() {
    local label="$1"
    local log_path="$2"

    [[ -n "$log_path" && -f "$log_path" ]] || return 0
    echo "[run_mapping] ${label} 日志：${log_path}"
    tail -n 80 -- "$log_path" || true
}

wait_for_stable_file() {
    local file_path="$1"
    local timeout_seconds="$2"
    local label="$3"
    local deadline=$((SECONDS + timeout_seconds))
    local last_size=""
    local current_size=""
    local stable_checks=0

    echo "[run_mapping] 等待${label}写入完成：${file_path}"
    while (( SECONDS <= deadline )); do
        if [[ -s "$file_path" ]]; then
            current_size="$(stat -c '%s' -- "$file_path" 2>/dev/null || true)"
            if [[ "$current_size" =~ ^[1-9][0-9]*$ ]]; then
                if [[ "$current_size" == "$last_size" ]]; then
                    stable_checks=$((stable_checks + 1))
                else
                    stable_checks=0
                fi
                last_size="$current_size"

                # Two consecutive unchanged observations mean the writer has
                # closed or paused long enough for the next state transition.
                if (( stable_checks >= 2 )); then
                    echo "[run_mapping] ${label}已稳定：${current_size} bytes。"
                    return 0
                fi
            else
                last_size=""
                stable_checks=0
            fi
        else
            last_size=""
            stable_checks=0
        fi
        sleep "$STATE_POLL_INTERVAL"
    done

    echo "[run_mapping] 等待${label}稳定超时：${file_path}" >&2
    return 1
}

wait_for_pcd2pgm_ready() {
    local pid="$1"
    local log_path="$2"
    local timeout_seconds="$3"
    local deadline=$((SECONDS + timeout_seconds))

    echo "[run_mapping] 监听 pcd2pgm 栅格计算状态：${log_path}"
    while (( SECONDS <= deadline )); do
        # This message is emitted after filtering and OccupancyGrid creation
        # in the current pcd2pgm implementation, immediately before the
        # publisher timer is created.
        if [[ -f "$log_path" ]] && \
            grep -Fq "After RadiusOutlier filtering:" "$log_path"; then
            if is_alive "$pid"; then
                echo "[run_mapping] 已检测到 pcd2pgm 栅格准备完成，启动 map_saver_cli。"
                return 0
            fi
            echo "[run_mapping] pcd2pgm 已输出完成标记，但进程已退出。" >&2
            return 1
        fi

        if ! is_alive "$pid"; then
            echo "[run_mapping] pcd2pgm 在输出栅格完成标记前退出。" >&2
            return 1
        fi
        sleep "$STATE_POLL_INTERVAL"
    done

    echo "[run_mapping] 等待 pcd2pgm 栅格计算超时（${timeout_seconds} 秒）。" >&2
    return 1
}

stop_process() {
    local pid="$1"
    local name="$2"

    if ! is_alive "$pid"; then
        reap "$pid"
        return 0
    fi

    echo "[run_mapping] 正在停止 ${name}..."
    send_signal "$pid" INT
    if ! wait_until_stopped "$pid" 10; then
        echo "[run_mapping] ${name} 未在 10 秒内退出，发送 SIGTERM。" >&2
        send_signal "$pid" TERM
    fi
    if ! wait_until_stopped "$pid" 5; then
        echo "[run_mapping] ${name} 未正常退出，发送 SIGKILL。" >&2
        send_signal "$pid" KILL
    fi
    reap "$pid"
}

clean_map() {
    CLEANED_MAP_PATH="$(cleaned_map_path "$MAP_FILE_PATH")"
    echo "[run_mapping] 原始点云：${MAP_FILE_PATH}"
    echo "[run_mapping] 清洗点云：${CLEANED_MAP_PATH}"

    wait_for_stable_file "$MAP_FILE_PATH" "$CLEAN_MAP_TIMEOUT" "原始点云" || return 1

    if ! ros2 pkg prefix map_cleaner >/dev/null 2>&1; then
        echo "[run_mapping] 未找到已安装的 map_cleaner ROS 2 包。" >&2
        echo "[run_mapping] 当前 AMENT_PREFIX_PATH：${AMENT_PREFIX_PATH:-<未设置>}" >&2
        echo "[run_mapping] 请在 Docker 内执行：" >&2
        echo "  cd /nav/flio_mapping" >&2
        echo "  ../.venv/bin/python /usr/bin/colcon build --symlink-install --cmake-clean-cache --packages-select map_cleaner pcd2pgm" >&2
        echo "  source /nav/flio_mapping/install/setup.bash" >&2
        return 1
    fi

    CLEANER_LOG_PATH="$(mktemp /tmp/run_mapping_map_cleaner.XXXXXX.log)" || {
        echo "[run_mapping] 无法创建 map_cleaner 日志文件。" >&2
        return 1
    }
    echo "[run_mapping] 启动 map_cleaner，状态日志：${CLEANER_LOG_PATH}"
    setsid ros2 run map_cleaner map_cleaner_node \
        --ros-args \
        -p "input_pcd:=${MAP_FILE_PATH}" \
        -p "output_pcd:=${CLEANED_MAP_PATH}" \
        -p "voxel_size:=0.05" \
        -p "voxel_filter_enabled:=false" \
        -p "structural_protection_enabled:=true" \
        -p "horizontal_normal_z_min:=0.70" \
        -p "planar_curvature_max:=0.015" \
        -p "human_cluster_filter_enabled:=true" \
        -p "human_cluster_voxel_size:=0.10" \
        -p "human_cluster_tolerance:=0.15" \
        -p "human_cluster_min_points:=12" \
        -p "human_min_height:=0.45" \
        -p "human_max_height:=2.60" \
        -p "human_min_width:=0.18" \
        -p "human_max_width:=1.40" \
        -p "human_min_vertical_ratio:=1.15" \
        -p "human_structure_support_radius:=0.12" \
        -p "human_structure_support_ratio:=0.25" \
        -p "sor_mean_k:=20" \
        -p "sor_stddev:=1.0" \
        -p "normal_k:=30" >"$CLEANER_LOG_PATH" 2>&1 &
    CLEANER_PID=$!

    local cleaner_status=124
    local cleaner_timed_out=0
    local cleaner_deadline=$((SECONDS + CLEAN_MAP_TIMEOUT))
    while is_alive "$CLEANER_PID"; do
        if (( SECONDS >= cleaner_deadline )); then
            cleaner_timed_out=1
            echo "[run_mapping] map_cleaner 超时，停止处理进程。" >&2
            stop_process "$CLEANER_PID" "map_cleaner"
            break
        fi
        sleep "$STATE_POLL_INTERVAL"
    done

    if (( cleaner_timed_out == 0 )); then
        set +e
        wait "$CLEANER_PID"
        cleaner_status=$?
        set -e
    fi
    CLEANER_PID=""
    print_log_tail "map_cleaner" "$CLEANER_LOG_PATH"

    if (( cleaner_status != 0 )); then
        echo "[run_mapping] map_cleaner 失败（状态码 ${cleaner_status}）。" >&2
        return 1
    fi

    wait_for_stable_file "$CLEANED_MAP_PATH" "$CLEAN_MAP_TIMEOUT" "清洗后点云" || return 1

    # 防止运行时仍加载到旧版 map_cleaner 生成的 PointXYZI 文件。
    local cleaned_fields
    cleaned_fields="$(awk '
        /^FIELDS[[:space:]]/ { fields = $0; next }
        /^DATA[[:space:]]/ { print fields; exit }
    ' "$CLEANED_MAP_PATH")"
    if [[ "$cleaned_fields" != *normal_x* ||
          "$cleaned_fields" != *normal_y* ||
          "$cleaned_fields" != *normal_z* ]]; then
        echo "[run_mapping] 清洗后的 PCD 不包含完整法向量字段：${cleaned_fields:-<未知>}" >&2
        echo "[run_mapping] 请重新编译 map_cleaner 后再运行 --clean-map。" >&2
        return 1
    fi
    echo "[run_mapping] 地图清洗完成。"
}

convert_map_to_pgm() {
    local input_path="$1"
    local map_saver_timeout="$MAP_SAVER_TIMEOUT"
    PGM_PREFIX="${input_path%.pcd}"

    # nav2_map_server declares save_map_timeout as a double. ROS 2 rejects an
    # integer override such as `120`, so normalize integer environment values.
    if [[ "$map_saver_timeout" != *.* ]]; then
        map_saver_timeout="${map_saver_timeout}.0"
    fi

    if ! ros2 pkg prefix pcd2pgm >/dev/null 2>&1; then
        echo "[run_mapping] 未找到已安装的 pcd2pgm ROS 2 包。" >&2
        return 1
    fi
    if ! ros2 pkg prefix nav2_map_server >/dev/null 2>&1; then
        echo "[run_mapping] 未找到 nav2_map_server，无法运行 map_saver_cli。" >&2
        return 1
    fi

    echo "[run_mapping] 启动 pcd2pgm，输入点云：${input_path}"
    echo "[run_mapping] PGM 输出前缀：${PGM_PREFIX}"
    echo "[run_mapping] PGM 转换话题：${PGM_MAP_TOPIC}"
    PCD2PGM_LOG_PATH="$(mktemp /tmp/run_mapping_pcd2pgm.XXXXXX.log)" || {
        echo "[run_mapping] 无法创建 pcd2pgm 日志文件。" >&2
        return 1
    }
    echo "[run_mapping] pcd2pgm 状态日志：${PCD2PGM_LOG_PATH}"
    setsid ros2 run pcd2pgm pcd2pgm_node \
        --ros-args \
        --params-file "$PCD2PGM_CONFIG" \
        -p "input_file:=${input_path}" \
        -p "map_topic_name:=${PGM_MAP_TOPIC}" \
        --log-level info >"$PCD2PGM_LOG_PATH" 2>&1 &
    PCD2PGM_PID=$!

    # Do not use a fixed startup sleep. Wait for the converter's own
    # post-filter/map-construction log marker so large PCDs get as much time as
    # PGM_READY_TIMEOUT requires.
    if ! wait_for_pcd2pgm_ready "$PCD2PGM_PID" "$PCD2PGM_LOG_PATH" \
        "$PGM_READY_TIMEOUT"; then
        print_log_tail "pcd2pgm" "$PCD2PGM_LOG_PATH"
        stop_process "$PCD2PGM_PID" "pcd2pgm"
        PCD2PGM_PID=""
        return 1
    fi

    local saver_status=0
    set +e
    timeout "${PGM_SAVE_TIMEOUT}s" \
        ros2 run nav2_map_server map_saver_cli \
        -t "$PGM_MAP_TOPIC" \
        -f "$PGM_PREFIX" \
        --ros-args \
        -p "save_map_timeout:=${map_saver_timeout}" \
        -p "map_subscribe_transient_local:=true"
    saver_status=$?
    set -e

    stop_process "$PCD2PGM_PID" "pcd2pgm"
    PCD2PGM_PID=""

    if (( saver_status != 0 )); then
        print_log_tail "pcd2pgm" "$PCD2PGM_LOG_PATH"
        echo "[run_mapping] map_saver_cli 失败（状态码 ${saver_status}）。" >&2
        return 1
    fi
    [[ -s "${PGM_PREFIX}.pgm" && -s "${PGM_PREFIX}.yaml" ]] || {
        echo "[run_mapping] map_saver_cli 返回成功，但 PGM/YAML 文件不完整。" >&2
        return 1
    }
    echo "[run_mapping] PGM/YAML 保存完成。"
}

publish_completion_callback() {
    echo "[run_mapping] 发布建图完成通知：${CALLBACK_TOPIC}"
    echo "[run_mapping] 消息类型：std_msgs/msg/String，内容：${CALLBACK_MESSAGE}"
    echo "[run_mapping] 将以 ${CALLBACK_RATE_HZ} Hz 发布 ${CALLBACK_DURATION} 秒。"

    local callback_status=0
    set +e
    timeout --signal=INT "${CALLBACK_DURATION}s" \
        ros2 topic pub --rate "$CALLBACK_RATE_HZ" "$CALLBACK_TOPIC" \
        std_msgs/msg/String "{data: '${CALLBACK_MESSAGE}'}"
    callback_status=$?
    set -e

    # timeout normally returns 124 after sending SIGINT; ros2 topic pub may
    # instead return the conventional SIGINT/SIGTERM status directly.
    if (( callback_status != 0 && callback_status != 124 &&
        callback_status != 130 && callback_status != 143 )); then
        echo "[run_mapping] 完成通知发布失败（状态码 ${callback_status}）。" >&2
        return 1
    fi
}

postprocess_map() {
    local pgm_input="$MAP_FILE_PATH"

    if (( CLEAN_MAP == 1 )); then
        clean_map || return 1
        pgm_input="$CLEANED_MAP_PATH"
    fi

    if (( PGM == 1 )); then
        convert_map_to_pgm "$pgm_input" || return 1
    fi

    write_latest_map_manifest "$pgm_input" || return 1

    if (( CALLBACK == 1 )); then
        publish_completion_callback || return 1
    fi
}

write_latest_map_manifest() {
    local selected_pcd="$1"
    local cleaned_name=""
    local map_yaml_name=""
    local existing_cleaned_path=""
    local manifest_tmp="${LATEST_MAP_MANIFEST}.tmp.$$"

    existing_cleaned_path="$(cleaned_map_path "$MAP_FILE_PATH")"
    if [[ -s "$existing_cleaned_path" ]]; then
        cleaned_name="${existing_cleaned_path##*/}"
        # A stale/previously generated cleaned file for this uniquely named
        # raw map is still the preferred localization source. The --pgm
        # input choice remains controlled separately by --clean-map.
        selected_pcd="$existing_cleaned_path"
    fi
    if [[ -n "$PGM_PREFIX" && -s "${PGM_PREFIX}.yaml" ]]; then
        map_yaml_name="${PGM_PREFIX##*/}.yaml"
    fi

    # Store file names rather than container-specific absolute paths. This
    # keeps the manifest usable from both /nav and the host checkout.
    if ! {
        printf 'version=1\n'
        printf 'map_dir=%s\n' "$MAP_DIR"
        printf 'raw_pcd=%s\n' "${MAP_FILE_PATH##*/}"
        printf 'cleaned_pcd=%s\n' "$cleaned_name"
        printf 'selected_pcd=%s\n' "${selected_pcd##*/}"
        printf 'map_yaml=%s\n' "$map_yaml_name"
    } > "$manifest_tmp"; then
        rm -f -- "$manifest_tmp"
        echo "[run_mapping] 无法写入最新地图记录：${LATEST_MAP_MANIFEST}" >&2
        return 1
    fi

    if ! mv -f -- "$manifest_tmp" "$LATEST_MAP_MANIFEST"; then
        rm -f -- "$manifest_tmp"
        echo "[run_mapping] 无法更新最新地图记录：${LATEST_MAP_MANIFEST}" >&2
        return 1
    fi
    echo "[run_mapping] 已更新最新地图记录：${LATEST_MAP_MANIFEST}"
}

save_map() {
    local response

    is_alive "$MAPPING_PID" || return 1

    echo "[run_mapping] 正在调用 /map_save，地图将保存到 ${MAP_FILE_PATH}..."
    if ! response="$(timeout "${MAP_SAVE_TIMEOUT}s" \
        ros2 service call /map_save std_srvs/srv/Trigger "{}" 2>&1)"; then
        printf '%s\n' "$response" >&2
        return 1
    fi

    printf '%s\n' "$response"
    if grep -Eq '(^|[[:space:]])success:[[:space:]]*false' <<< "$response"; then
        return 1
    fi

    [[ -s "$MAP_FILE_PATH" ]] || {
        echo "[run_mapping] /map_save 返回成功，但未找到有效 PCD：${MAP_FILE_PATH}" >&2
        return 1
    }

    # /map_save may return as soon as the file is created. Wait until its size
    # stops changing before handing it to map_cleaner or pcd2pgm.
    wait_for_stable_file "$MAP_FILE_PATH" "$MAP_SAVE_TIMEOUT" "原始点云" || return 1
}

start_bag_recording() {
    (( RECORD_BAG == 1 )) || return 0

    mkdir -p "$BAG_DIR"
    BAG_PATH="$(next_bag_path)"
    echo "[run_mapping] 开始录制 Livox 原始数据：${BAG_PATH}"
    echo "[run_mapping] rosbag 话题：/livox/lidar /livox/imu"

    setsid ros2 bag record -o "$BAG_PATH" /livox/lidar /livox/imu &
    BAG_PID=$!

    # Give rosbag2 a moment to create metadata.yaml and its storage backend.
    sleep 1
    if ! is_alive "$BAG_PID"; then
        bag_status=1
        set +e
        wait "$BAG_PID"
        bag_status=$?
        set -e
        die "rosbag2 启动失败（状态码 ${bag_status}）。"
    fi
}

cleanup() {
    local exit_code="${1:-0}"
    local postprocess_status=0

    (( CLEANING_UP == 0 )) || return 0
    CLEANING_UP=1
    trap - INT TERM EXIT

    # Save while FAST-LIO and the sensor stream are still alive. This lets the
    # mapping executor finish its current callbacks before answering /map_save.
    if is_alive "$MAPPING_PID"; then
        if ! save_map; then
            echo "[run_mapping] 警告：/map_save 调用失败，未能确认 PCD 已保存。" >&2
        fi
    fi

    # Then stop the sensor and close rosbag2 so its final data is flushed.
    stop_process "$DRIVER_PID" "Livox 驱动"
    stop_process "$BAG_PID" "rosbag2 原始数据录制"
    stop_process "$MAPPING_PID" "FAST-LIO 建图"

    if [[ -s "$MAP_FILE_PATH" ]]; then
        if ! postprocess_map; then
            postprocess_status=1
            echo "[run_mapping] 地图后处理未完整成功。" >&2
        fi
    elif (( CLEAN_MAP == 1 || PGM == 1 || CALLBACK == 1 )); then
        postprocess_status=1
        echo "[run_mapping] 未找到已保存的原始 PCD，跳过地图后处理。" >&2
    fi

    if (( exit_code == 0 && postprocess_status != 0 )); then
        exit_code=1
    fi

    exit "$exit_code"
}

trap 'cleanup 130' INT
trap 'cleanup 143' TERM
trap 'cleanup "$?"' EXIT

echo "[run_mapping] 工作目录：$WORKSPACE_DIR"
echo "[run_mapping] 已加载：ROS 2 + .venv + Livox + fast_lio_map"
echo "[run_mapping] avoid_cpu_cores=${AVOID_CPU_CORES:-<disabled>}"
mkdir -p "$MAP_DIR"
MAP_FILE_PATH="$(next_map_path)"
echo "[run_mapping] 本次地图文件：${MAP_FILE_PATH}"
echo "[run_mapping] 启动 Livox MID360 驱动..."

# Keep each ros2 launch in its own session. Both processes still inherit this
# shell's stdout/stderr, so their logs remain visible in this one terminal.
setsid "${CPU_AFFINITY_COMMAND[@]}" \
    ros2 launch livox_ros_driver2 msg_MID360_launch.py &
DRIVER_PID=$!

echo "[run_mapping] Livox PID=${DRIVER_PID}，等待 ${STARTUP_DELAY} 秒后启动建图。"
startup_deadline=$((SECONDS + STARTUP_DELAY))
while (( SECONDS < startup_deadline )); do
    if ! is_alive "$DRIVER_PID"; then
        driver_status=1
        set +e
        wait "$DRIVER_PID"
        driver_status=$?
        set -e
        echo "[run_mapping] Livox 驱动在建图启动前退出（状态码 ${driver_status}）。" >&2
        exit "$driver_status"
    fi
    sleep 0.2
done

start_bag_recording

echo "[run_mapping] 启动 FAST-LIO MID360 建图..."
setsid "${CPU_AFFINITY_COMMAND[@]}" \
    ros2 launch fast_lio_map mapping.launch.py \
    config_file:=mid360.yaml \
    "map_file_path:=${MAP_FILE_PATH}" \
    "avoid_cpu_cores:=${AVOID_CPU_CORES}" &
MAPPING_PID=$!
echo "[run_mapping] 建图 PID=${MAPPING_PID}。按 Ctrl+C 将保存地图并停止两个程序。"

WAIT_PIDS=("$DRIVER_PID" "$MAPPING_PID")
if [[ -n "$BAG_PID" ]]; then
    WAIT_PIDS+=("$BAG_PID")
fi

set +e
wait -n "${WAIT_PIDS[@]}"
child_status=$?
set -e

echo "[run_mapping] 一个 ROS 进程已退出（状态码 ${child_status}），开始清理其余进程。" >&2
cleanup "$child_status"
