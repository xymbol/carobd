# AGENTS.md

carobd: OBD-II reader (Rust) for the car-screen apps. Publishes `engine` events on
`$XDG_RUNTIME_DIR/carscreen/obd.sock`; gauges (https://github.com/xymbol/gauges) and cartop
(https://github.com/xymbol/cartop) read it. Read README.md first.

- `src/elm.rs` ELM327 commands and answers; `src/pids.rs` the PIDs and their formulas;
  `src/sim.rs` the simulator; `src/publish.rs` the socket; `src/rfcomm.rs` Bluetooth Classic;
  `src/serial.rs` USB and /dev/rfcomm.
- `cargo test`; end to end: `carobd sim` plus `carobd --tcp 127.0.0.1:35000` and
  `socat - UNIX-CONNECT:$XDG_RUNTIME_DIR/carscreen/obd.sock`.
- Tested with an OBDLink MX+ (STN2255) on RFCOMM channel 1. "Host is down" means it is
  unpowered (no LEDs; a sleeping MX+ still blinks green every 3 s) or held by another host
  (one host at a time; turn the phone's Bluetooth off). Blue slow blink: waiting for a known
  host.
- Some cars (CAN 11/500) have the transmission (7E9) answer engine load as 0 next to the
  engine (7E8). carobd keeps asking every module, with headers on (ATH1) so each answer names
  its module: supported lists are merged (a reading only another module offers is still
  read) and the engine's answer wins when several answer. Never narrow to one module or one
  car's readings. On CAN the fast readings share one request (boost, PID 70, alone), which
  reaches the five-a-second cap over Bluetooth; one at a time it was about 2.5 to 3.5.

Commit titles 50 characters at most, no em or en dashes; trailers read `Co-authored-by:`.

App names are one lowercase word (`carscreen`, `cartop`, `gauges`, `carview`, `carobd`). They
take a capital only where the position needs one: `#` headings, app launchers and window
titles, and the start of a sentence. The capital is title case, first letter only:
`Cartop`.
