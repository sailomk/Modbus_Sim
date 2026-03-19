#!/usr/bin/env bash

# Simple runner for modbus_rtu_simulator.py
# Supports modes: serial, tcp, both

set -euo pipefail

# Defaults
MODE="serial"
SERIAL_PORT="/tmp/vmodem1"
CLIENT_PORT="/tmp/vmodem2"
BAUDRATE=9600
TCP_HOST="127.0.0.1"
TCP_PORT=5020
SLAVE_ID=1
NUM_DEVICES=1
PATTERN="sine"

show_help(){
  cat <<EOF
Usage: $(basename "$0") [options]

Options:
  --mode MODE         server mode: serial|tcp|both (default: serial)
  --serial-port PATH  serial device for simulator (default: /tmp/vmodem1)
  --client-port PATH  serial device for client (default: /tmp/vmodem2)
  --baudrate N        serial baudrate (default: 19200)
  --tcp-host HOST     TCP host to bind (default: 127.0.0.1)
  --tcp-port PORT     TCP port to bind (default: 5020)
  --slave-id ID       Starting slave id (default: 1)
  --num-devices N     Number of devices to simulate (default: 1)
  --pattern PATTERN   Data pattern for registers (default: sine)
  -h, --help          show this help

Available Patterns:
  sine      - Sinusoidal waveform (400-600 range)
  pulse     - Pulse: high (1000) for 1s, low (100) for 1s
  increment - Counter: 0->10000 incrementing
  decrement - Counter: 10000->0 decrementing
  triangle  - Triangle waveform (0-1000 range)
  sawtooth  - Sawtooth waveform (0-1000 range)
  random    - Pseudo-random values (100-2000 range)
  constant  - Static values by device ID

Examples:
  # TCP with 16 devices, sine wave
  ./run_modbus_sim.sh --mode tcp --num-devices 16 --pattern sine

  # Serial with 10 devices, pulse pattern
  ./run_modbus_sim.sh --mode serial --num-devices 10 --pattern pulse

  # Both modes with increment pattern
  ./run_modbus_sim.sh --mode both --num-devices 8 --pattern increment
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --mode)
      MODE="$2"; shift 2 ;;
    --serial-port)
      SERIAL_PORT="$2"; shift 2 ;;
    --client-port)
      CLIENT_PORT="$2"; shift 2 ;;
    --baudrate)
      BAUDRATE="$2"; shift 2 ;;
    --tcp-host)
      TCP_HOST="$2"; shift 2 ;;
    --tcp-port)
      TCP_PORT="$2"; shift 2 ;;
    --slave-id)
      SLAVE_ID="$2"; shift 2 ;;
    --num-devices)
      NUM_DEVICES="$2"; shift 2 ;;
    --pattern)
      PATTERN="$2"; shift 2 ;;
    --update-rate)
      UPDATE_RATE="$2"; shift 2 ;;
    --pattern-period)
      PATTERN_PERIOD="$2"; shift 2 ;;      
    -h|--help)
      show_help; exit 0 ;;
    *)
      echo "Unknown option: $1" >&2; show_help; exit 1 ;;
  esac
done

SOCAT_PID=""
cleanup(){
  if [[ -n "${SOCAT_PID}" ]]; then
    echo "Stopping socat (pid ${SOCAT_PID})..."
    kill "${SOCAT_PID}" 2>/dev/null || true
    wait "${SOCAT_PID}" 2>/dev/null || true
  fi
}
trap cleanup EXIT

create_virtual_ports(){
  if [[ -e "${SERIAL_PORT}" && -e "${CLIENT_PORT}" ]]; then
    echo "Virtual ports already exist: ${SERIAL_PORT}, ${CLIENT_PORT}"
    return
  fi

  if ! command -v socat >/dev/null 2>&1; then
    echo "socat is required to create virtual serial ports but was not found." >&2
    echo "Install socat (brew install socat) or create ports manually." >&2
    exit 1
  fi

  echo "Creating virtual serial ports: ${SERIAL_PORT} (simulator) <-> ${CLIENT_PORT} (client)"
  socat -d -d pty,raw,echo=0,link="${SERIAL_PORT}" pty,raw,echo=0,link="${CLIENT_PORT}" &
  SOCAT_PID=$!
  # give socat a moment to create devices
  sleep 1
  if [[ ! -e "${SERIAL_PORT}" || ! -e "${CLIENT_PORT}" ]]; then
    echo "Failed to create virtual ports." >&2
    cleanup
    exit 1
  fi
  echo "Created: ${SERIAL_PORT} and ${CLIENT_PORT} (socat pid ${SOCAT_PID})"
}

echo "=== Modbus Simulator Runner ==="
echo "Mode: ${MODE}"

case "${MODE}" in
  serial)
    create_virtual_ports
    echo "Starting serial simulator: ${NUM_DEVICES} device(s) with ${PATTERN} pattern (press Ctrl+C to stop)..."
    #exec python3 modbus_rtu_simulator.py --mode serial --serial-port "${SERIAL_PORT}" --baudrate "${BAUDRATE}" --slave-id "${SLAVE_ID}" --num-devices "${NUM_DEVICES}" --pattern "${PATTERN}"
    exec python3 modbus_fast.py --mode serial --serial-port "${SERIAL_PORT}" --baudrate "${BAUDRATE}" --slave-id "${SLAVE_ID}" --num-devices "${NUM_DEVICES}" --pattern "${PATTERN}" --update-rate "${UPDATE_RATE}" --pattern-period "${PATTERN_PERIOD}";;
  tcp)
    echo "Starting TCP simulator: ${NUM_DEVICES} device(s) with ${PATTERN} pattern on ${TCP_HOST}:${TCP_PORT} (press Ctrl+C to stop)..."
    exec python3 modbus_fast.py --mode tcp --tcp-host "${TCP_HOST}" --tcp-port "${TCP_PORT}" --slave-id "${SLAVE_ID}" --num-devices "${NUM_DEVICES}" --pattern "${PATTERN}" --update-rate "${UPDATE_RATE}" --pattern-period "${PATTERN_PERIOD}";;
  both)
    create_virtual_ports
    echo "Starting both serial and TCP: ${NUM_DEVICES} device(s) with ${PATTERN} pattern (press Ctrl+C to stop)..."
    #exec python3 modbus_rtu_simulator.py --mode both --serial-port "${SERIAL_PORT}" --tcp-host "${TCP_HOST}" --tcp-port "${TCP_PORT}" --slave-id "${SLAVE_ID}" --num-devices "${NUM_DEVICES}" --pattern "${PATTERN}"
    exec python3 modbus_fast.py --mode both --serial-port "${SERIAL_PORT}" --tcp-host "${TCP_HOST}" --tcp-port "${TCP_PORT}" --slave-id "${SLAVE_ID}" --num-devices "${NUM_DEVICES}" --pattern "${PATTERN}" --update-rate "${UPDATE_RATE}" --pattern-period "${PATTERN_PERIOD}";;
  *)
    echo "Unknown mode: ${MODE}" >&2; show_help; exit 1 ;;
esac
