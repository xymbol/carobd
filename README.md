# Carobd

Reads a car's engine data through an ELM327-compatible OBD-II adapter and publishes it on a
local socket for apps such as [gauges](https://github.com/xymbol/gauges) and
[cartop](https://github.com/xymbol/cartop). Tested with an OBDLink MX+ over Bluetooth; it
also has a built-in simulator.

## Run

```sh
cargo build --release
target/release/carobd --bt 00:04:3E:AB:CD:EF          # a paired OBDLink MX+ (or any Bluetooth ELM327)
target/release/carobd --serial /dev/ttyUSB0           # a USB adapter
target/release/carobd --tcp 192.168.0.10:35000        # a Wi-Fi adapter
target/release/carobd --bt 00:04:3E:AB:CD:EF --once   # read everything once, print JSON, exit
```

At the desk, the simulator stands in for an adapter in a running car (idle, a pull through
the gears, cruising, braking, warming up):

```sh
target/release/carobd sim                              # an ELM327 on 127.0.0.1:35000
target/release/carobd sim --without 5C                # a car without oil temperature
target/release/carobd sim --mil P0171,P0300           # a car with the check engine light on
target/release/carobd --tcp 127.0.0.1:35000
```

## Run as a service

carobd can run on its own as a user service, so no app has to start it. It uses the adapter
only while an app is listening on its socket: the first app to connect brings it up, and a
minute after the last one leaves it lets the adapter go, so the adapter can sleep and a phone
app can use it. Install it and name the adapter, with the same options as the command line:

```sh
cargo install --path . --root ~/.cargo
mkdir -p ~/.config/carobd ~/.config/systemd/user
echo "--bt 00:04:3E:AB:CD:EF" > ~/.config/carobd/config
cp carobd.service ~/.config/systemd/user/
systemctl --user enable --now carobd
```

Only one app can use the adapter at a time: while gauges or cartop is open, stop the service
(`systemctl --user stop carobd`) before a phone app or `carobd --once`, and start it again
after. Its log:
`journalctl --user -u carobd`.

## What it reads

It asks the car which readings it supports (mode 01, every range up to E0) and reads only
those. Every cycle: RPM, speed, engine load, throttle, boost (the turbo's own sensor, PID 70)
and torque (PID 62). Every 2 s: coolant, oil and intake temperatures, battery voltage, fuel
level, barometric pressure, the reference torque, and manifold pressure on cars with a boost
sensor (every cycle without one). At most five updates a second. On CAN, carobd asks for up
to six readings in one request when the car answers that way, so a cycle is one round trip.

Worked out from those: `boost_kpa`, boost as gauge pressure (the boost sensor, or manifold
pressure without one, minus barometric: negative is vacuum), and `torque_nm` (torque percent
times the reference torque). Answers longer than one CAN frame (PID 70) are put back
together.

## The check engine light

When the car reports it, carobd reads the check engine light at connect and every 30 s,
with the stored trouble codes behind it and the pending ones (seen once, not confirmed yet).
They go out in the `obd` event as `mil`, `codes` and `pending`, at once when they change,
and in `--once`'s output. Only the emissions codes every car shares are read, from the
engine and the transmission; airbag, ABS and body codes need the maker's own tools.

## Learning each car

carobd reads the car's VIN (mode 09) and keeps a profile per car in
`~/.local/state/carobd/cars/<VIN>.json`: for every reading, how often it was asked, how often
it answered, and the lowest and highest value seen (boost and torque in Nm too). From it:

- A reading the car has never answered in 20 tries is skipped, and asked once a session in
  case that changed.
- A reading that fails 10 times in a row is asked only every 30 s that session.
- The learned ranges go out in the `obd` event (`"ranges": {"rpm": [760, 6450], ...}`),
  refreshed every 15 s, so apps can size their gauges to the car.

Nothing is written for a particular car: it is all observed.

## The socket

`$XDG_RUNTIME_DIR/carscreen/obd.sock` (`--socket` to change), one JSON object per line, like
carscreen's events socket. A new client gets `hello`, the latest `obd` and `engine`, then live
ones:

```json
{"event":"obd","t":1795995749.4,"state":"connected","adapter":"STN2255 v5.13.1","protocol":"AUTO, ISO 15765-4 (CAN 11/500)","car":"<VIN>","supported":["rpm","speed_kmh","coolant_c"],"ranges":{"rpm":[760,6450],"coolant_c":[21,104]},"mil":false,"codes":[],"pending":[]}
{"event":"engine","t":1795995749.4,"rpm":2150,"speed_kmh":48,"load_pct":34,"throttle_pct":18,"coolant_c":89,"oil_c":95,"intake_c":28,"battery_v":14.1,"fuel_pct":62,"boost_kpa":45.2,"boost_sensor_kpa":146.2,"map_kpa":140,"baro_kpa":101,"torque_nm":175,"torque_pct":70,"torque_ref_nm":250}
{"event":"obd","t":1795995760.1,"state":"disconnected","error":"..."}
{"event":"engine","t":1795995760.1,"stale":true}
{"event":"obd","t":1795995821.3,"state":"idle"}
```

Every module that answers is read: on CAN, answers carry the module's identifier, the
supported lists of all modules are merged, and when several modules answer the same request
the engine's (7E8) wins, otherwise the lowest address. One car's transmission reports engine
load as 0 next to the engine's real value; without this the reading flickered. Fields no
module supports are left out. When the adapter goes away carobd says so,
sends one `engine` with `"stale": true`, and keeps trying every 3 s. With no app listening
for a minute it sends `"state": "idle"` and a stale `engine`, and stops using the adapter
until an app connects.

## OBDLink MX+

Pair it once: press its button (the LED flashes), then in one `bluetoothctl` session run
`scan on`, wait for "OBDLink MX+", `pair <address>`, `trust <address>`. The laptop forgets an
unpaired device when the scan ends, so scan and pair together. It talks to one device at a
time: close the OBDLink app on the phone first.

## License

MIT, see LICENSE.
