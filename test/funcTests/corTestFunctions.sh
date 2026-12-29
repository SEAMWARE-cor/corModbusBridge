# SPDX-License-Identifier: Apache-2.0
#
# corTestFunctions.sh - the verbs this repo's tests use; corTest sources it into every section
#
# A test starts a broker that loads THIS build of the plugin (by path - nothing is installed), on a port
# of its own, with ramDB as its store: no database server is needed. A test waits on and asserts on what
# the API says, never on the broker's log - the log is kept for reading when a test fails.
#
#   MODBUS_BROKER   the broker binary (default: coraine on PATH - the coraine package, or
#                 `. <dir>/install/env` after coraine-build)
#   MODBUS_PORT     its port (default 19153 - clear of a broker on 1026 and of coraine's own test ports)
#   MODBUS_PLUGIN   the plugin under test (default: modbus.so in this repo)
#   MODBUS_DEVICE_PORT   where tools/modbusDevice.py, the device, listens (default 19154)
#   MODBUS_CONTROL_PORT  ... and is told what to be (default 19254)
#   MODBUS_TEST_DIR scratch directory: the bridge configuration, the pids and the logs
#
MODBUS_BROKER="${MODBUS_BROKER:-coraine}"
MODBUS_PORT="${MODBUS_PORT:-19153}"
MODBUS_DEVICE_PORT="${MODBUS_DEVICE_PORT:-19154}"
MODBUS_CONTROL_PORT="${MODBUS_CONTROL_PORT:-19254}"
MODBUS_PLUGIN="${MODBUS_PLUGIN:-${REPO_ROOT:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)}/modbus.so}"
MODBUS_TEST_DIR="${MODBUS_TEST_DIR:-/tmp/modbus-bridge-test}"


# -----------------------------------------------------------------------------
#
# brokerStart [broker options...] - start the broker with the plugin and $MODBUS_TEST_DIR/bridges.json
#
# Returns once the port answers; 1 (with the log's tail on stderr) if the broker died on the way.
#
brokerStart() {
  brokerStop

  "$MODBUS_BROKER" --port "$MODBUS_PORT" --pretty-print 2 --httpEndpoint "http://localhost:$MODBUS_PORT" \
                 --database ramDB --bridges "$MODBUS_PLUGIN" --bridgeConfig "$MODBUS_TEST_DIR/bridges.json" "$@" \
                 > "$MODBUS_TEST_DIR/broker.log" 2>&1 &
  echo $! > "$MODBUS_TEST_DIR/broker.pid"

  local i
  for ((i = 0; i < 100; i++)); do
    curl -s -o /dev/null "localhost:$MODBUS_PORT/ngsi-ld/v1/types" && return 0
    if ! kill -0 "$(cat "$MODBUS_TEST_DIR/broker.pid")" 2>/dev/null; then
      echo "brokerStart: the broker died - $MODBUS_TEST_DIR/broker.log:" >&2
      tail -20 "$MODBUS_TEST_DIR/broker.log" >&2
      return 1
    fi
    sleep 0.1
  done

  echo "brokerStart: no answer on port $MODBUS_PORT after 10s" >&2
  return 1
}


# -----------------------------------------------------------------------------
#
# brokerStop - stop the broker brokerStart started (by its pid, never by name)
#
brokerStop() {
  local pidFile="$MODBUS_TEST_DIR/broker.pid"
  [ -f "$pidFile" ] || return 0

  local pid i
  pid=$(cat "$pidFile")
  kill "$pid" 2>/dev/null
  for ((i = 0; i < 50; i++)); do
    kill -0 "$pid" 2>/dev/null || break
    sleep 0.1
  done
  kill -9 "$pid" 2>/dev/null
  rm -f "$pidFile"
}


# -----------------------------------------------------------------------------
#
# entityAwait <entityId> <attr> <text> [seconds] - wait until GET the attribute (keyValues) contains <text>
#
entityAwait() {
  local url="localhost:$MODBUS_PORT/ngsi-ld/v1/entities/$1?options=keyValues&attrs=$2" secs="${4:-10}" i

  for ((i = 0; i < secs * 10; i++)); do
    curl -s "$url" | grep -qF -- "$3" && return 0
    sleep 0.1
  done

  echo "entityAwait: $1/$2 is $(curl -s "$url"), without '$3', after ${secs}s" >&2
  return 1
}


# -----------------------------------------------------------------------------
#
# entityGet <entityId> <attrs> [options] - the entity's attributes, JSON with sorted members
#
entityGet() {
  curl -s "localhost:$MODBUS_PORT/ngsi-ld/v1/entities/$1?attrs=$2${3:+&options=$3}" \
    | python3 -c 'import sys, json; print(json.dumps(json.load(sys.stdin), indent=2, sort_keys=True))'
}


# -----------------------------------------------------------------------------
#
# attrPatch <entityId> <attr> <body> - PATCH one attribute; prints the HTTP status
#
attrPatch() {
  curl -s -o /dev/null -w "%{http_code}\n" -X PATCH "localhost:$MODBUS_PORT/ngsi-ld/v1/entities/$1/attrs/$2" \
       -H 'Content-Type: application/json' -d "$3"
}


# -----------------------------------------------------------------------------
#
# channels - one line per Channel: endpoint, status, counters - and why, when it is dormant
#
channels() {
  curl -s "localhost:$MODBUS_PORT/ngsi-ld/v1/channels" | python3 -c 'import sys, json
for c in sorted(json.load(sys.stdin), key=lambda c: c["channelTarget"]):
  line = "%s %s samplesIn=%s samplesOut=%s" % (c["channelTarget"], c["status"], c.get("samplesIn"), c.get("samplesOut"))
  print(line if c["status"] == "available" else "%s - %s" % (line, c.get("statusReason")))'
}


# -----------------------------------------------------------------------------
#
# api <verb> <path> [body] - a request to the broker; prints the HTTP status, and the detail of an error
#
api() {
  curl -s -w '\n%{http_code}\n' -X "$1" "localhost:$MODBUS_PORT/ngsi-ld/$2" -H 'Content-Type: application/json' ${3:+-d "$3"} |
    python3 -c 'import sys, json
*body, status = sys.stdin.read().rstrip("\n").split("\n")
body = "".join(body)
print(status if status[0] == "2" else "%s %s" % (status, json.loads(body).get("detail")))'
}


# -----------------------------------------------------------------------------
#
# deviceStart / deviceStop - a Modbus TCP device: every register 0, every coil off
#
deviceStart() {
  python3 "$REPO_ROOT/test/funcTests/tools/modbusDevice.py" "$MODBUS_DEVICE_PORT" "$MODBUS_CONTROL_PORT" > "$MODBUS_TEST_DIR/device.log" 2>&1 &
  echo $! > "$MODBUS_TEST_DIR/device.pid"

  local i
  for ((i = 0; i < 100; i++)); do
    curl -s -o /dev/null "localhost:$MODBUS_CONTROL_PORT/writes" && return 0
    sleep 0.1
  done

  echo "deviceStart: no answer on port $MODBUS_CONTROL_PORT after 10s" >&2
  return 1
}

deviceStop() {
  [ -f "$MODBUS_TEST_DIR/device.pid" ] || return 0
  kill "$(cat "$MODBUS_TEST_DIR/device.pid")" 2>/dev/null
  rm -f "$MODBUS_TEST_DIR/device.pid"
}


# -----------------------------------------------------------------------------
#
# deviceSet <table> <address> <value>... - registers or coils, from address on
# deviceMode <mode> [exception code]     - normal, silent, exception, closing
# deviceAwait <table> <address> <JSON array> - wait until they have these values, then print them
#
deviceSet() {
  local table="$1" address="$2"
  shift 2
  curl -s -o /dev/null "localhost:$MODBUS_CONTROL_PORT/set" -d "{\"table\": \"$table\", \"addr\": $address, \"values\": [$(IFS=,; echo "$*")]}"
}

deviceMode() {
  curl -s -o /dev/null "localhost:$MODBUS_CONTROL_PORT/mode" -d "{\"mode\": \"$1\", \"code\": ${2:-2}}"
}

deviceAwait() {
  local url="localhost:$MODBUS_CONTROL_PORT/get?table=$1&addr=$2&count=$(echo "$3" | tr ',' '\n' | wc -l)" i
  for ((i = 0; i < 100; i++)); do
    [ "$(curl -s "$url")" == "$3" ] && break
    sleep 0.1
  done
  echo "$1/$2: $(curl -s "$url")"
}


# -----------------------------------------------------------------------------
#
# statusAwait <attr> <status> - wait until the attribute of T1 has that modbusStatus, then print both
#
statusAwait() {
  local i
  for ((i = 0; i < 100; i++)); do
    curl -s "localhost:$MODBUS_PORT/ngsi-ld/v1/entities/urn:ngsi-ld:Tank:T1?attrs=$1" | python3 -c 'import sys, json
a = json.load(sys.stdin)[sys.argv[1]]
status = a.get("modbusStatus", {}).get("value")
if status != sys.argv[2]: sys.exit(1)
print(status, a["value"])' "$1" "$2" && return 0
    sleep 0.1
  done

  echo "statusAwait: $1 is not $2 after 10s" >&2
  return 1
}
