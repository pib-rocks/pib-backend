# Bricklet, SSR and motor-power preflight

Use this before a robot is handed to children, after rewiring a stack, and after
a hardware-variant switch. It answers one question: are the controllers stored in
the database the devices brickd reports right now?

The check is read-only. It does not write a controller row, does not set a UID,
and does not move a motor. It reports what it found and leaves the decision to a
person.

## Run it

```bash
python tools/bricklet_preflight.py --base-url http://localhost:5000
```

or read the endpoint directly:

```bash
curl --fail http://localhost:5000/api/bricklet/preflight
```

Exit status of the tool: `0` everything matched, `1` the wiring is not ready,
`2` the API could not be asked at all.

## What is compared

Every controller of kind `tinkerforge_bricklet` is matched against the
enumeration by its **configured UID and device type**, never by port order - the
stack answers in an order that has nothing to do with controller numbers. The
detected name carries the hardware revision (`Servo Bricklet 2.0`), so the
configured type is matched as a prefix.

Each controller entry has a `state`:

| state | meaning |
| --- | --- |
| `ok` | the configured UID is connected and is the configured type |
| `missing_uid` | no UID configured; `candidates` lists connected devices of the expected type that no other controller claims |
| `not_connected` | a UID is configured and brickd does not report it |
| `type_mismatch` | the UID is connected but is a different device (e.g. a servo UID stored on the relay controller) |

`issues` carries a stable `code` (the state, plus `missing_ssr` and
`ssr_not_connected`), the controller number, and a message. The relay gets its
own code because without it the motors never get power.

`motorPower` is `null`: no read-only API reports the relay's switched state or
the supply voltage of the motor bus, and a guess would be worse than "unknown".

## When the daemon is down

An unreachable brickd or a missing `tinkerforge` package is a `503` with an
`error` message. The body is never `ok: true` - a robot whose motors cannot be
powered must not look ready.

## Fixing what it reports

Enter the UID with the existing write path, one controller at a time, using
either the candidates the report listed or the UID printed on the device:

```bash
curl --fail --request PUT --header 'Content-Type: application/json' \
  --data '{"uid": "2mg7"}' http://localhost:5000/api/bricklet/1
```

Then run the preflight again. It is the same command as the verification step in
the hardware-variant-switch runbook.
