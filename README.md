# corModbusBridge

The **Modbus TCP bridge** for coraine: a `modbus.so` that carries values between
Modbus registers and NGSI-LD entity attributes - polled registers in, attribute
writes out.

The user documentation - configuration, Channels, `channelInfo`, what is and is
not supported - is coraine's
[doc/modbus-bridge.md](https://github.com/SEAMWARE/coraine/blob/main/doc/modbus-bridge.md).

**A demo** - an OpenPLC water tank, read and controlled over NGSI-LD - is in [DEMO.md](DEMO.md).

## The shape of it

- **One Bridge is one Modbus server** (`host:port`, default unit, poll interval). The configuration file's
  Bridge (alias `modbus`) is one; more devices are more Bridges, made over the broker's API (bridge ABI 17:
  `bridgeAdd`, `bridgeUpdate`, `bridgeDel` and the `inst*` slots) - each its own connection and thread,
  its `bridgeOptions` the file's `modbus.server` member. coraine's doc/modbus-bridge.md § 4.1.
- **One Channel is one value in it.** The endpoint is the *address* -
  `[unit/<n>/]coil|discrete|holding|input/<address>` - and how to read it (type,
  word order, scale, poll, deadband) is the Channel's `channelInfo`, key-value
  pairs as NGSI-LD's `receiverInfo` (bridge ABI 9).
- **Modbus pushes nothing**, so the plugin polls - one thread per Bridge, one
  request at a time - and reports a value only when it changed beyond its
  deadband.
- **A write is queued** and sent by that same thread, never from the broker
  thread that changed the attribute.

## The contract

`corBridge` holds it: `BridgeDriver.h` is what this fills in, `BridgeBroker.h`
is what the broker hands back. The plugin never learns what an entity is -
which register corresponds to which attribute is a Channel, and Channels live
in the broker.

## Building

No dependency beyond libc: Modbus TCP is a socket and a seven-byte header.

    make                  # modbus.so, debug (traces compiled in)
    make BUILD=release
    make install          # to /opt/seamware/plugins/bridge (PLUGIN_DIR)
    make contract         # does it still satisfy BridgeDriver.h?

The sibling cor repos are expected beside this one (`COR_LIBS ?= ..`); the
corLibs umbrella clones and builds it with the rest.

## Testing

    make unit            # the unit tests: no broker, no device - test/unitTests/
    make unit-san        # ... under the address and undefined-behaviour sanitizers
    make unit-valgrind   # ... under valgrind
    make test            # the functional tests: a broker with this plugin, and a device
    make coverage        # both, and the lines that they ran

The unit tests register and drive the plugin as the broker does, with corBridge's
`bridgeTestBroker` on the broker's side and `fakeDevice.c` in the network's place: a
device that answers as the Modbus specification says, or in one of the wrong ways it
has. Together with the functional tests they reach every line; keep it so.

The functional tests (`test/funcTests/cases/*.test`, run by corTest) start `coraine`
from `PATH` on port 19153 with ramDB - no database server - and `tools/modbusDevice.py`,
a Modbus TCP device in plain Python, on 19154 (it is told what to hold and how to
behave on 19254). `MODBUS_BROKER`, `MODBUS_PORT`, `MODBUS_DEVICE_PORT`,
`MODBUS_CONTROL_PORT` and `MODBUS_TEST_DIR` override; the logs are in
`/tmp/modbus-bridge-test`. coraine's own suite has a test of this bridge too
(`bridge_modbus.test`).
