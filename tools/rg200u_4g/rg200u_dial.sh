#!/usr/bin/env bash
# Bring up the Quectel RG200U-CN data call and leave usb0 addressing to NetworkManager.
#
# The previous at_order.sh also ran busybox udhcpc. udhcpc's deconfig flushes
# usb0, while NetworkManager ("rg200u-4g") is already the DHCP client, so the
# address sometimes never comes back. This script does not run a second DHCP client.
#
# Exit codes:
#   0  usb0 has an IPv4 address
#   10 usbnet mode was changed; the modem will re-enumerate USB
#   1  dial did not produce an address
set -uo pipefail

BAUD=115200
MAX_RETRIES=5
LOG_TAG=rg200u-4g
LOCK_FILE=/run/lock/rg200u-4g.lock
NM_CONN="rg200u-4g"
USB_IF=usb0
PORT_BY_ID="/dev/serial/by-id/usb-Quectel_RG200U-CN_0123456789ABCDEF-if04-port0"
PORT_FALLBACK=/dev/ttyUSB2
REFRESH=0
PORT=""
LAST_RESPONSE=""

usage() {
    echo "Usage: $0 [--refresh]" >&2
    echo "  --refresh  re-send QNETDEVCTL even when the module already reports an address" >&2
}

log() {
    printf '%s\n' "$*" >&2
    logger -t "$LOG_TAG" -- "$*" 2>/dev/null || true
}

require_root() {
    if [ "$(id -u)" -ne 0 ]; then
        log "must run as root"
        exit 1
    fi
}

resolve_port() {
    if [ -c "$PORT_BY_ID" ]; then
        PORT=$PORT_BY_ID
        return 0
    fi
    if [ -c "$PORT_FALLBACK" ]; then
        PORT=$PORT_FALLBACK
        return 0
    fi
    log "AT port not found ($PORT_BY_ID or $PORT_FALLBACK)"
    return 1
}

drain_port() {
    timeout 0.3 socat -u "${PORT},b${BAUD},raw,echo=0" - >/dev/null 2>&1 || true
}

clean_response() {
    printf '%s\n' "$1" | tr -d '\r' | sed 's/^[[:space:]]*//'
}

response_failed() {
    local text
    text=$(clean_response "$1")
    printf '%s\n' "$text" | grep -Eq '(^|[+])(CME |CMS )?ERROR'
}

response_ok() {
    local text
    text=$(clean_response "$1")
    if response_failed "$text"; then
        return 1
    fi
    printf '%s\n' "$text" | grep -Eq '^OK[[:space:]]*$'
}

at_cmd() {
    local cmd=$1
    local desc=$2
    local timeout_s=${3:-8}
    local retries=${4:-$MAX_RETRIES}
    local attempt=1
    local response=""

    log "AT: $cmd ($desc)"
    while [ "$attempt" -le "$retries" ]; do
        drain_port
        response=$(timeout "$timeout_s" socat - "${PORT},b${BAUD},raw,echo=0,crlf" 2>/dev/null <<EOF
${cmd}
EOF
) || true
        LAST_RESPONSE=$(clean_response "$response")
        printf '=== %s attempt %s ===\n%s\n' "$desc" "$attempt" "$LAST_RESPONSE" >&2
        if response_ok "$LAST_RESPONSE"; then
            log "AT ok: $desc"
            return 0
        fi
        if response_failed "$LAST_RESPONSE"; then
            log "AT error: $desc: $(printf '%s\n' "$LAST_RESPONSE" | grep -E 'ERROR' | head -n 1)"
        else
            log "AT timeout: $desc (attempt $attempt/$retries)"
        fi
        attempt=$((attempt + 1))
        sleep 1
    done
    return 1
}

host_ipv4() {
    ip -4 -o addr show dev "$USB_IF" scope global 2>/dev/null | awk '{print $4; exit}'
}

module_ipv4() {
    local ip=""
    if ! at_cmd 'AT+QNETDEVSTATUS=1' 'query data call' 8; then
        printf ''
        return 1
    fi
    ip=$(printf '%s\n' "$LAST_RESPONSE" | grep -oE '\+QNETDEVSTATUS: *[0-9]{1,3}(\.[0-9]{1,3}){3}' | head -n 1 | grep -oE '[0-9]{1,3}(\.[0-9]{1,3}){3}' | head -n 1)
    printf '%s' "$ip"
    [ -n "$ip" ]
}

registration_state() {
    local cmd=$1
    local prefix=$2
    local stat=""
    if ! at_cmd "$cmd" "$prefix registration" 5 2; then
        printf ''
        return 1
    fi
    stat=$(printf '%s\n' "$LAST_RESPONSE" | sed -n "s/.*${prefix}: *[0-9][0-9]* *, *\\([0-9][0-9]*\\).*/\\1/p" | head -n 1)
    printf '%s' "$stat"
}

is_registered() {
    local stat
    stat=$(registration_state 'AT+CEREG?' '+CEREG')
    [ "$stat" = 1 ] || [ "$stat" = 5 ] && return 0
    stat=$(registration_state 'AT+C5GREG?' '+C5GREG')
    [ "$stat" = 1 ] || [ "$stat" = 5 ]
}

ensure_sim() {
    local attempt=1
    while [ "$attempt" -le 8 ]; do
        if at_cmd 'AT+CPIN?' 'SIM status' 8 1 \
            && printf '%s\n' "$LAST_RESPONSE" | grep -q '+CPIN: READY'; then
            return 0
        fi
        log "SIM not ready (attempt $attempt/8)"
        attempt=$((attempt + 1))
        sleep 2
    done
    return 1
}

ensure_registered() {
    local poll
    if is_registered; then
        return 0
    fi
    log "not registered, selecting operator once"
    at_cmd 'AT+COPS=0' 'automatic operator selection' 90 1 || true
    poll=0
    while [ "$poll" -lt 12 ]; do
        if is_registered; then
            return 0
        fi
        poll=$((poll + 1))
        sleep 5
    done
    log "still not registered"
    return 1
}

ensure_usbnet() {
    local mode=""
    if ! at_cmd 'AT+QCFG="usbnet"' 'query usbnet' 5 2; then
        log "could not read usbnet mode; leaving it unchanged"
        return 0
    fi
    mode=$(printf '%s\n' "$LAST_RESPONSE" | sed -n 's/.*+QCFG: *"usbnet", *\([0-9][0-9]*\).*/\1/p' | head -n 1)
    if [ "$mode" = 5 ]; then
        return 0
    fi
    log "usbnet mode is ${mode:-unknown}, setting NCM (5); USB will re-enumerate"
    at_cmd 'AT+QCFG="usbnet",5' 'set usbnet ncm' 8 1 || return 1
    return 10
}

wait_carrier() {
    local i
    for i in $(seq 1 20); do
        if ip link show "$USB_IF" 2>/dev/null | grep -q 'LOWER_UP'; then
            return 0
        fi
        sleep 1
    done
    log "$USB_IF carrier did not come up"
    return 1
}

ensure_nm_connection() {
    if nmcli -t -f NAME connection show | grep -Fxq "$NM_CONN"; then
        nmcli connection modify "$NM_CONN" \
            connection.interface-name "$USB_IF" \
            connection.autoconnect yes \
            ipv4.method auto \
            ipv4.may-fail no
        return 0
    fi
    log "creating NetworkManager connection $NM_CONN"
    nmcli connection add type ethernet ifname "$USB_IF" con-name "$NM_CONN" \
        connection.autoconnect yes \
        ipv4.method auto \
        ipv4.may-fail no \
        ipv4.route-metric 700
}

bring_up_nm() {
    local i ip
    ip=$(host_ipv4 || true)
    if [ -n "$ip" ]; then
        log "$USB_IF already has $ip"
        return 0
    fi
    wait_carrier || true
    ensure_nm_connection
    log "requesting NetworkManager DHCP on $USB_IF"
    nmcli connection up "$NM_CONN" ifname "$USB_IF" || true
    for i in $(seq 1 20); do
        ip=$(host_ipv4 || true)
        if [ -n "$ip" ]; then
            log "$USB_IF address $ip"
            return 0
        fi
        sleep 1
    done
    log "NetworkManager did not assign an address on $USB_IF"
    return 1
}

connect_netdev() {
    local ip="" poll
    ip=$(module_ipv4 || true)
    if [ -n "$ip" ] && [ "$REFRESH" -eq 0 ]; then
        log "module data call already up: $ip"
        return 0
    fi
    at_cmd 'AT+QNETDEVCTL=1,1,1' 'connect usb netdev' 20 3 || return 1
    poll=0
    while [ "$poll" -lt 10 ]; do
        ip=$(module_ipv4 || true)
        if [ -n "$ip" ]; then
            log "module data call address $ip"
            return 0
        fi
        poll=$((poll + 1))
        sleep 1
    done
    log "QNETDEVCTL returned but status has no IPv4 yet"
    return 0
}

main() {
    local usbnet_rc=0
    require_root
    mkdir -p /run/lock
    exec 9>"$LOCK_FILE"
    flock -w 120 9

    resolve_port || exit 1
    command -v socat >/dev/null 2>&1 || { log "socat is not installed"; exit 1; }
    command -v nmcli >/dev/null 2>&1 || { log "nmcli is not installed"; exit 1; }

    at_cmd 'AT' 'module reachability' 5 5 || exit 1
    ensure_sim || exit 1
    ensure_usbnet
    usbnet_rc=$?
    if [ "$usbnet_rc" -eq 10 ]; then
        exit 10
    fi
    if [ "$usbnet_rc" -ne 0 ]; then
        exit 1
    fi
    ensure_registered || exit 1
    at_cmd 'AT+CGMR' 'firmware version' 5 2 || true
    at_cmd 'AT+QENG="servingcell"' 'serving cell' 8 2 || true
    connect_netdev || exit 1
    bring_up_nm || exit 1
    exit 0
}

while [ $# -gt 0 ]; do
    case $1 in
        --refresh)
            REFRESH=1
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            usage
            exit 1
            ;;
    esac
    shift
done

main
