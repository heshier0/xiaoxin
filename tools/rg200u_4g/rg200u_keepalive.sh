#!/usr/bin/env bash
# Keep the RG200U usb0 data path up.
#
# Missing IPv4 is repaired immediately by rg200u_dial.sh (AT dial only when the
# module itself has no address; otherwise NetworkManager is asked to DHCP).
# Ping failures are tolerated for a few minutes before a single QNETDEVCTL refresh,
# so a short radio fade does not tear the PDP down.
set -uo pipefail

SCRIPT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
DIAL=$SCRIPT_DIR/rg200u_dial.sh
USB_IF=usb0
LOG_TAG=rg200u-4g
STATE_FILE=/run/rg200u-4g.state
CHECK_INTERVAL=${RG200U_CHECK_INTERVAL:-15}
PING_FAIL_LIMIT=${RG200U_PING_FAIL_LIMIT:-12}
PORT_BY_ID="/dev/serial/by-id/usb-Quectel_RG200U-CN_0123456789ABCDEF-if04-port0"
PORT_FALLBACK=/dev/ttyUSB2

ping_failures=0

log() {
    printf '%s\n' "$*"
    logger -t "$LOG_TAG" -- "$*" 2>/dev/null || true
}

write_state() {
    local action=$1
    local ip=$2
    printf 'time=%s\naction=%s\nhost_ip=%s\nping_failures=%s\n' \
        "$(date '+%F %T')" "$action" "$ip" "$ping_failures" >"$STATE_FILE" 2>/dev/null || true
}

port_present() {
    [ -c "$PORT_BY_ID" ] || [ -c "$PORT_FALLBACK" ]
}

host_ipv4() {
    ip -4 -o addr show dev "$USB_IF" scope global 2>/dev/null | awk '{print $4; exit}'
}

usb0_reachable() {
    ping -I "$USB_IF" -c 1 -W 3 223.5.5.5 >/dev/null 2>&1 \
        || ping -I "$USB_IF" -c 1 -W 3 8.8.8.8 >/dev/null 2>&1
}

run_dial() {
    local mode=$1
    local rc=0
    if [ "$mode" = refresh ]; then
        "$DIAL" --refresh
    else
        "$DIAL"
    fi
    rc=$?
    if [ "$rc" -eq 10 ]; then
        log "usbnet changed to NCM, waiting for the modem to re-enumerate"
        sleep 8
        local i
        for i in $(seq 1 30); do
            if port_present && ip link show "$USB_IF" >/dev/null 2>&1; then
                break
            fi
            sleep 2
        done
    elif [ "$rc" -ne 0 ]; then
        log "dial exited $rc"
    fi
    return 0
}

if [ "$(id -u)" -ne 0 ]; then
    log "must run as root"
    exit 1
fi
if [ ! -x "$DIAL" ]; then
    log "dial script is not executable: $DIAL"
    exit 1
fi

log "keepalive started (interval ${CHECK_INTERVAL}s, ping limit ${PING_FAIL_LIMIT})"
if nmcli -t -f NAME connection show 2>/dev/null | grep -Fxq "rg200u-4g"; then
    nmcli connection modify "rg200u-4g" \
        connection.interface-name "$USB_IF" \
        connection.autoconnect yes \
        ipv4.method auto \
        ipv4.may-fail no \
        || log "could not set ipv4.may-fail no on rg200u-4g"
fi

while true; do
    ip_now=$(host_ipv4 || true)
    if ! port_present; then
        log "AT port missing, waiting"
        write_state waiting-port "${ip_now:-}"
        ping_failures=0
        sleep 5
        continue
    fi
    if ! ip link show "$USB_IF" >/dev/null 2>&1; then
        log "$USB_IF missing, waiting"
        write_state waiting-usb0 ""
        ping_failures=0
        sleep 5
        continue
    fi

    ip_now=$(host_ipv4 || true)
    if [ -z "$ip_now" ]; then
        log "$USB_IF has no IPv4, repairing"
        write_state dial ""
        ping_failures=0
        run_dial repair
        sleep "$CHECK_INTERVAL"
        continue
    fi

    if usb0_reachable; then
        if [ "$ping_failures" -ne 0 ]; then
            log "$USB_IF reachable again at $ip_now"
        fi
        ping_failures=0
        write_state online "$ip_now"
        sleep "$CHECK_INTERVAL"
        continue
    fi

    ping_failures=$((ping_failures + 1))
    log "$USB_IF $ip_now ping failed ($ping_failures/$PING_FAIL_LIMIT)"
    write_state ping-fail "$ip_now"
    if [ "$ping_failures" -ge "$PING_FAIL_LIMIT" ]; then
        log "refreshing the data call after repeated ping failures"
        write_state refresh "$ip_now"
        run_dial refresh
        ping_failures=0
    fi
    sleep "$CHECK_INTERVAL"
done
