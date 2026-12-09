#!/usr/bin/env bash
# Set Berxel network camera to a static IP via vendor SDK tool.
#
# Prerequisites:
#   - Camera linked to host NIC, powered on
#   - Run as root (raw socket)
#   - Berxel SDK in berxel_camera/thirdParty/berxel_sdk (or set BERXEL_SDK_LIBRARY)
#
# Usage:
#   sudo ./set_camera_ip.sh
#   sudo ./set_camera_ip.sh enp2s0 192.168.200.2
#   sudo CAMERA_IF=enp2s0 CAMERA_IP=192.168.200.2 ./set_camera_ip.sh
#
# After camera reboots (~5s), configure host NIC manually (same subnet as camera).

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PKG_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
CAMERA_IF="${CAMERA_IF:-${1:-}}"
CAMERA_IP="${CAMERA_IP:-${2:-}}"

resolve_berxel_sdk_root() {
  if [[ -n "${BERXEL_SDK_LIBRARY:-}" ]]; then
    echo "${BERXEL_SDK_LIBRARY}"
    return
  fi
  if [[ -d "${PKG_DIR}/thirdParty/berxel_sdk" ]]; then
    echo "${PKG_DIR}/thirdParty/berxel_sdk"
    return
  fi
  local install_share
  install_share="$(cd "${SCRIPT_DIR}/.." && pwd)"
  if [[ -d "${install_share}/berxel_sdk" ]]; then
    echo "${install_share}"
    return
  fi
  echo ""
}

resolve_hawk_autoset_bin() {
  local sdk_root
  sdk_root="$(resolve_berxel_sdk_root)"
  if [[ -z "${sdk_root}" ]]; then
    echo ""
    return
  fi
  if [[ -x "${sdk_root}/samples/bin/HawkAutoSetNetInfo" ]]; then
    echo "${sdk_root}/samples/bin/HawkAutoSetNetInfo"
    return
  fi
  if [[ -x "${sdk_root}/berxel_sdk/bin/HawkAutoSetNetInfo" ]]; then
    echo "${sdk_root}/berxel_sdk/bin/HawkAutoSetNetInfo"
    return
  fi
  echo ""
}

list_physical_interfaces() {
  ip -o link show | awk -F': ' '{print $2}' | grep -v '^lo$' | cut -d@ -f1
}

is_valid_ipv4() {
  local ip="$1"
  local o1 o2 o3 o4
  IFS=. read -r o1 o2 o3 o4 <<< "${ip}"
  [[ "${o1}" =~ ^[0-9]+$ && "${o2}" =~ ^[0-9]+$ && "${o3}" =~ ^[0-9]+$ && "${o4}" =~ ^[0-9]+$ ]] \
    || return 1
  for o in "${o1}" "${o2}" "${o3}" "${o4}"; do
    (( o >= 0 && o <= 255 )) || return 1
  done
}

derive_pc_ip() {
  echo "${1%.*}.1"
}

prompt_value() {
  local var_name="$1"
  local prompt_text="$2"
  local default_value="${3:-}"
  local value

  if [[ -n "${!var_name:-}" ]]; then
    return 0
  fi

  if [[ ! -t 0 ]]; then
    if [[ -n "${default_value}" ]]; then
      printf -v "${var_name}" '%s' "${default_value}"
      return 0
    fi
    echo "Error: ${var_name} not set (non-interactive terminal)." >&2
    exit 1
  fi

  while true; do
    if [[ -n "${default_value}" ]]; then
      read -r -p "${prompt_text} [${default_value}]: " value
      value="${value:-${default_value}}"
    else
      read -r -p "${prompt_text}: " value
    fi
    if [[ -n "${value}" ]]; then
      printf -v "${var_name}" '%s' "${value}"
      return 0
    fi
    echo "  不能为空，请重新输入。"
  done
}

SDK_BIN="$(resolve_hawk_autoset_bin)"
INI_TMP="$(mktemp /tmp/berxel_netconfig.XXXXXX.ini)"

cleanup() {
  rm -f "${INI_TMP}"
}
trap cleanup EXIT

if [[ "${EUID}" -ne 0 ]]; then
  echo "Error: run as root (sudo)." >&2
  exit 1
fi

if [[ ! -x "${SDK_BIN}" ]]; then
  local_candidates=(
    "${PKG_DIR}/thirdParty/berxel_sdk/samples/bin/HawkAutoSetNetInfo"
    "${PKG_DIR}/thirdParty/berxel_sdk/berxel_sdk/bin/HawkAutoSetNetInfo"
  )
  for candidate in "${local_candidates[@]}"; do
    if [[ -f "${candidate}" && ! -x "${candidate}" ]]; then
      echo "Error: HawkAutoSetNetInfo exists but is not executable: ${candidate}" >&2
      echo "  Fix: chmod +x \"${candidate}\"" >&2
      exit 1
    fi
  done
  echo "Error: HawkAutoSetNetInfo not found under ${PKG_DIR}/thirdParty/berxel_sdk" >&2
  echo "  Build it: cd thirdParty/berxel_sdk/samples/src/HawkAutoSetNetInfo && make" >&2
  echo "  Or set BERXEL_SDK_LIBRARY to your SDK install path." >&2
  exit 1
fi

if [[ -z "${CAMERA_IF}" ]]; then
  echo "可用网口:"
  list_physical_interfaces | sed 's/^/  /'
  echo ""
fi
prompt_value CAMERA_IF "请输入连接相机的网口名称"

while ! ip link show "${CAMERA_IF}" >/dev/null 2>&1; do
  echo "Error: 网口不存在: ${CAMERA_IF}" >&2
  CAMERA_IF=""
  prompt_value CAMERA_IF "请重新输入网口名称"
done

prompt_value CAMERA_IP "请输入相机目标 IP" "192.168.200.2"
while ! is_valid_ipv4 "${CAMERA_IP}"; do
  echo "Error: 无效的 IP 地址: ${CAMERA_IP}" >&2
  CAMERA_IP=""
  prompt_value CAMERA_IP "请重新输入相机目标 IP" "192.168.200.2"
done

PC_IP="${PC_IP:-$(derive_pc_ip "${CAMERA_IP}")}"
NETMASK="${NETMASK:-255.255.255.0}"

HOST_MAC="$(cat "/sys/class/net/${CAMERA_IF}/address")"
echo ""
echo "Camera interface: ${CAMERA_IF} (${HOST_MAC})"
echo "Target camera IP: ${CAMERA_IP}, camera gateway: ${PC_IP}"

# HawkAutoSetNetInfo enumerates NICs via ioctl; interface must be UP with an IPv4 address.
echo "Bringing up ${CAMERA_IF} for SDK discovery..."
ip link set "${CAMERA_IF}" up
for _ in $(seq 1 15); do
  carrier="$(cat "/sys/class/net/${CAMERA_IF}/carrier" 2>/dev/null || echo 0)"
  if [[ "${carrier}" == "1" ]]; then
    break
  fi
  echo "  waiting for link carrier on ${CAMERA_IF}..."
  sleep 2
done
if ! ip -4 addr show dev "${CAMERA_IF}" | grep -q 'inet '; then
  # Temporary address so ioctl lists this NIC; camera discovery uses L2, not routing.
  ip addr add "${PC_IP}/24" dev "${CAMERA_IF}" 2>/dev/null \
    || ip addr add 192.168.100.11/24 dev "${CAMERA_IF}"
fi

cat > "${INI_TMP}" <<EOF
[Host]
mac=${HOST_MAC}
[Device]
dhcp=1
ip=${CAMERA_IP}
mask=${NETMASK}
gateway=${PC_IP}
EOF
cat "${INI_TMP}"

echo "Searching device and applying network config (camera will reboot)..."
"${SDK_BIN}" "${INI_TMP}"

echo ""
echo "Waiting for camera link and reboot (up to 60s)..."
for _ in $(seq 1 30); do
  carrier="$(cat "/sys/class/net/${CAMERA_IF}/carrier" 2>/dev/null || echo 0)"
  if [[ "${carrier}" == "1" ]]; then
    break
  fi
  sleep 2
done

if command -v python3 >/dev/null 2>&1 && [[ -f "/media/midea/Extreme SSD/camera_test/scripts/probe_berxel_sdk.py" ]]; then
  SDK_ROOT="$(resolve_berxel_sdk_root)"
  if [[ -n "${SDK_ROOT}" && -d "${SDK_ROOT}/libs" ]]; then
    echo "Probing Berxel SDK (optional; use ROS launch for final check)..."
    BERXEL_SDK_LIBRARY="${SDK_ROOT}" \
      LD_LIBRARY_PATH="${SDK_ROOT}/libs:${LD_LIBRARY_PATH:-}" \
      python3 "/media/midea/Extreme SSD/camera_test/scripts/probe_berxel_sdk.py" || true
  fi
fi

echo ""
echo "Done. Camera IP set to ${CAMERA_IP} (gateway ${PC_IP})."
echo "请手动配置主机网口 ${CAMERA_IF} 为同网段 IP（建议 ${PC_IP}/24）。"
echo "配置完成后可用 ping ${CAMERA_IP} 验证连通性。"
echo "Launch ROS with: ros2 launch berxel_camera_ros2 berxel_camera_iHawk100.launch.py"
