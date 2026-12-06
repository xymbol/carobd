//! carobd: reads a car's engine data through an ELM327-compatible OBD adapter (OBDLink MX+
//! over Bluetooth, a USB adapter, or the built-in simulator over TCP) and publishes it as
//! `engine` events on a local socket for apps such as gauges and cartop.

mod config;
mod elm;
mod pids;
mod profile;
mod publish;
mod rfcomm;
mod serial;
mod sim;

use std::io::{Read, Write};
use std::net::TcpStream;
use std::path::PathBuf;
use std::thread;
use std::time::{Duration, Instant};

use anyhow::{Context, Result, bail};
use serde_json::{Map, Value, json};

use config::{Link, Options};
use profile::Profile;
use publish::Publisher;

const USAGE: &str = "\
usage: carobd [--bt ADDRESS [--channel N] | --serial PATH [--baud N] | --tcp HOST:PORT] [--socket PATH] [--once]
       carobd sim [--listen HOST:PORT] [--without PID,...] [--mil CODE,...]

  --bt ADDRESS    a paired Bluetooth Classic adapter, such as the OBDLink MX+ (channel 1)
  --serial PATH   a USB adapter or /dev/rfcomm0 (baud 115200)
  --tcp ADDR      a Wi-Fi adapter or the simulator (127.0.0.1:35000)
  --socket PATH   where apps read engine events ($XDG_RUNTIME_DIR/carscreen/obd.sock)
  --once          read every supported value once, print it as JSON and exit
                  Without an adapter, carobd reads one from ~/.config/carobd/config.
  sim             an ELM327 stand-in in a running car, for testing without one
  --without       PIDs the simulated car does not support, in hex (5C for oil temperature)
  --mil           trouble codes that light the simulated car's check engine light (P0171,P0300)";

/// Slow readings (temperatures, fuel, battery) are read this often; fast ones every cycle.
const SLOW_EVERY: Duration = Duration::from_secs(2);
/// At most five updates a second: enough for a needle, and a fast adapter (or the simulator)
/// does not flood the apps.
const CYCLE: Duration = Duration::from_millis(200);
const RETRY: Duration = Duration::from_secs(3);
/// A reading that fails this many times in a row is asked only every BACKOFF.
const FAILS_BEFORE_BACKOFF: u32 = 10;
const BACKOFF: Duration = Duration::from_secs(30);
/// How often the `obd` event is sent again with the latest learned ranges.
const RANGES_EVERY: Duration = Duration::from_secs(15);
/// With no app listening this long, carobd lets the adapter go, so it can sleep and a phone
/// app can have it; the next app to connect brings it back.
const IDLE_AFTER: Duration = Duration::from_secs(60);
/// CAN takes up to six PIDs in one request.
const BATCH: usize = 6;
/// How often the check engine light and the trouble codes are read.
const CHECK_EVERY: Duration = Duration::from_secs(30);

fn main() -> Result<()> {
    let mut args = std::env::args().skip(1).peekable();
    if args.peek().map(String::as_str) == Some("sim") {
        args.next();
        let mut options = sim::Options { listen: "127.0.0.1:35000".into(), without: Vec::new(), codes: Vec::new() };
        while let Some(arg) = args.next() {
            match arg.as_str() {
                "--listen" => options.listen = args.next().context("--listen HOST:PORT")?,
                "--without" => {
                    options.without = args
                        .next()
                        .context("--without PID,...")?
                        .split(',')
                        .map(|p| u8::from_str_radix(p.trim().trim_start_matches("0x"), 16))
                        .collect::<Result<_, _>>()
                        .context("PIDs in hex, such as 5C")?
                }
                "--mil" => {
                    options.codes = args
                        .next()
                        .context("--mil CODE,...")?
                        .split(',')
                        .map(|c| sim::code_bytes(c).with_context(|| format!("{c:?} is not a trouble code, such as P0171")))
                        .collect::<Result<_>>()?
                }
                _ => bail!("unknown argument {arg}\n{USAGE}"),
            }
        }
        return sim::run(options);
    }

    let cli = match Options::parse(args) {
        Ok(cli) => cli,
        Err(e) => bail!("{e:#}\n{USAGE}"),
    };
    if cli.help {
        println!("{USAGE}");
        return Ok(());
    }
    // An adapter on the command line skips the config file; otherwise the file names it, and
    // the command line's other options (--socket, --once) still apply.
    let options = if cli.link.is_some() {
        cli
    } else {
        let path = config::path();
        match config::read(&path).map(|file| file.merge(cli)) {
            Ok(options) => options,
            Err(e) => {
                eprintln!("carobd: {e:#}\n{}", config::example(&path));
                std::process::exit(config::EX_CONFIG);
            }
        }
    };
    let Options { link, socket, once, .. } = options;
    let link = link.context(USAGE)?;
    let socket = socket.unwrap_or_else(publish::default_path);

    if once {
        let mut elm = elm::Elm::new(open(&link)?);
        let identity = elm.init()?;
        let mut session = Session::start(&mut elm, None)?;
        let mut values = Map::new();
        session.read(&mut elm, true, &mut values)?;
        let trouble = session.check(&mut elm)?;
        session.profile.save(true);
        let mut out = json!({"adapter": identity.adapter, "protocol": session.protocol,
                             "car": session.profile.car, "supported": session.names(), "values": values,
                             "learned": session.profile.ranges()});
        if let Some(trouble) = trouble {
            trouble.add_to(&mut out);
        }
        println!("{}", serde_json::to_string_pretty(&out)?);
        return Ok(());
    }

    let publisher = Publisher::start(&socket)?;
    eprintln!("carobd: publishing on {}", publisher.path().display());
    // A plain flag: the loop notices within one cycle, and the publisher's Drop removes the
    // socket file on the way out.
    for signal in [libc::SIGINT, libc::SIGTERM] {
        // SAFETY: the handler only stores to an atomic.
        unsafe { libc::signal(signal, on_signal as *const () as libc::sighandler_t) };
    }
    // The same failure again (the car away all night, as a service) is not logged or sent
    // again: one line per change, not one every RETRY.
    let mut last_error = None;
    let mut idle = false;
    loop {
        if STOP.load(std::sync::atomic::Ordering::Relaxed) {
            return Ok(());
        }
        if !publisher.wanted(IDLE_AFTER) {
            if !idle {
                eprintln!("carobd: no app is listening; the adapter is free");
                publisher.publish("obd", json!({"state": "idle"}));
                publisher.publish("engine", json!({"stale": true}));
                idle = true;
                last_error = None;
            }
            thread::sleep(Duration::from_millis(200));
            continue;
        }
        if idle {
            eprintln!("carobd: an app is listening; connecting");
            idle = false;
        }
        let mut connected = false;
        match run(&link, &publisher, &mut connected) {
            // Stopped, or nobody listening any more.
            Ok(()) => continue,
            Err(e) => {
                let error = format!("{e:#}");
                if connected || last_error.as_ref() != Some(&error) {
                    eprintln!("carobd: {error}; trying again every {}s", RETRY.as_secs());
                    publisher.publish("obd", json!({"state": "disconnected", "error": error}));
                    publisher.publish("engine", json!({"stale": true}));
                    last_error = Some(error);
                }
            }
        }
        thread::sleep(RETRY);
    }
}

static STOP: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

extern "C" fn on_signal(_: libc::c_int) {
    STOP.store(true, std::sync::atomic::Ordering::Relaxed);
}

trait Io: Read + Write {}
impl<T: Read + Write> Io for T {}

fn open(link: &Link) -> Result<Box<dyn Io>> {
    Ok(match link {
        Link::Bluetooth(address, channel) => Box::new(
            rfcomm::Rfcomm::connect(address, *channel)
                .with_context(|| format!("connecting to {address} over Bluetooth (paired and in range?)"))?,
        ),
        Link::Serial(path, baud) => {
            Box::new(serial::Serial::open(path, *baud).with_context(|| format!("opening {}", path.display()))?)
        }
        Link::Tcp(address) => {
            let stream = TcpStream::connect(address).with_context(|| format!("connecting to {address}"))?;
            stream.set_read_timeout(Some(Duration::from_millis(500)))?;
            // One short command, one short answer: don't let Nagle hold either back.
            stream.set_nodelay(true)?;
            Box::new(stream)
        }
    })
}

/// What the car supports, found once per connection, and what carobd has learned about it.
struct Session {
    pids: Vec<&'static pids::Pid>,
    protocol: String,
    /// The car has a boost sensor (PID 70), so manifold pressure can be read slowly.
    boost_sensor: bool,
    profile: Profile,
    /// Per PID: failures in a row this session, and when it was last asked.
    fails: std::collections::HashMap<u8, (u32, Instant)>,
    /// The car reports the check engine light (mode 01 PID 01).
    status: bool,
    /// The car answers several PIDs in one request, so a cycle is one round trip.
    batch: bool,
}

/// The check engine light and the trouble codes behind it.
#[derive(Debug, Clone, PartialEq)]
struct Trouble {
    mil: bool,
    /// Stored codes (mode 03): what lights the light.
    codes: Vec<String>,
    /// Pending codes (mode 07): seen once, not confirmed yet.
    pending: Vec<String>,
}

impl Trouble {
    fn add_to(&self, event: &mut Value) {
        event["mil"] = json!(self.mil);
        event["codes"] = json!(self.codes);
        event["pending"] = json!(self.pending);
    }
}

impl Session {
    /// `profiles` overrides where car profiles live (tests).
    fn start<T: Read + Write>(elm: &mut elm::Elm<T>, profiles: Option<PathBuf>) -> Result<Self> {
        // The first request makes the adapter find the car's protocol.
        if elm.read_pid(0x00, true)?.is_none() {
            bail!("the car does not answer OBD requests (ignition on?)");
        }
        let protocol = elm.protocol();
        // Label every answer with its module, so the engine's value wins over another
        // module's answer to the same request; if that breaks the answers, go without.
        if elm.label_modules(&protocol) && elm.read_pid_all(0x00, false)?.is_empty() {
            eprintln!("carobd: answers stopped with headers on; going without");
            elm.unlabel_modules();
        }
        // Every module's list counts: a reading only another module offers is still read.
        let mut supported = Vec::new();
        let mut base = 0u8;
        loop {
            let answers = elm.read_pid_all(base, false)?;
            let mut more = false;
            for (module, bitmap) in &answers {
                let pids = pids::supported(base, bitmap);
                more |= pids.contains(&(base + 0x20));
                if !module.is_empty() {
                    eprintln!("carobd: module {module} supports {}", pids.iter().map(|p| format!("{p:02X}")).collect::<Vec<_>>().join(" "));
                }
                supported.extend(pids);
            }
            // The last PID of a range says whether the next range exists.
            if !more || base >= 0xC0 {
                break;
            }
            base += 0x20;
        }
        // The VIN tells cars apart, so each keeps its own profile.
        let vin = elm.read_vin().unwrap_or(None);
        let car = vin.clone().unwrap_or_else(|| "unknown".to_owned());
        match &vin {
            Some(v) => eprintln!("carobd: car {}… (VIN)", &v[..3]),
            None => eprintln!("carobd: the car gives no VIN; learning into the shared profile"),
        }
        let mut profile = Profile::load(&car, profiles);
        // Readings this car has never answered are asked once now, in case that changed,
        // and skipped if they still do not answer.
        let mut pids = Vec::new();
        for pid in pids::PIDS.iter().filter(|p| supported.contains(&p.pid)) {
            if profile.never_answers(pid.key) {
                let answer = elm
                    .read_pid(pid.pid, false)?
                    .and_then(|d| if d.len() >= pid.bytes { (pid.decode)(&d) } else { None });
                profile.record(pid.key, answer);
                if answer.is_none() {
                    eprintln!("carobd: skipping {} (never answered in this car)", pid.key);
                    continue;
                }
            }
            pids.push(pid);
        }
        Ok(Self {
            pids,
            protocol,
            boost_sensor: supported.contains(&0x70),
            profile,
            fails: Default::default(),
            status: supported.contains(&0x01),
            batch: false,
        })
        .map(|mut session| {
            session.batch = session.try_batch(elm);
            session
        })
    }

    /// Whether the car answers two readings asked together, as CAN cars should; otherwise
    /// carobd asks one at a time.
    fn try_batch<T: Read + Write>(&self, elm: &mut elm::Elm<T>) -> bool {
        let pair: Vec<_> = self.pids.iter().filter(|p| batchable(p)).take(2).map(|p| (p.pid, p.bytes)).collect();
        if !self.protocol.contains("CAN") || pair.len() < 2 {
            return false;
        }
        let ok = elm.read_many(&pair).is_ok_and(|answers| pair.iter().all(|(p, _)| answers.iter().any(|(_, q, _)| q == p)));
        eprintln!("carobd: {}", if ok { "asking several readings per request" } else { "asking one reading per request" });
        ok
    }

    /// The check engine light and the codes behind it; None when the car does not report it.
    fn check<T: Read + Write>(&mut self, elm: &mut elm::Elm<T>) -> Result<Option<Trouble>> {
        if !self.status {
            return Ok(None);
        }
        let Some((mil, count)) = elm.read_status()? else { return Ok(None) };
        let can = self.protocol.contains("CAN");
        let codes = if count > 0 || mil { elm.read_codes(0x03, can)? } else { Vec::new() };
        let pending = elm.read_codes(0x07, can)?;
        Ok(Some(Trouble { mil, codes, pending }))
    }

    fn names(&self) -> Vec<&'static str> {
        self.pids.iter().map(|p| p.key).collect()
    }

    /// Reads the fast PIDs, and the slow ones when `slow`, into `values`.
    fn read<T: Read + Write>(&mut self, elm: &mut elm::Elm<T>, slow: bool, values: &mut Map<String, Value>) -> Result<()> {
        let mut due = Vec::new();
        for pid in self.pids.clone() {
            let fast = pid.fast && !(pid.pid == 0x0B && self.boost_sensor);
            if !fast && !slow {
                continue;
            }
            // A reading that keeps failing is asked less often, so it does not slow the rest.
            if let Some((fails, last)) = self.fails.get(&pid.pid)
                && *fails >= FAILS_BEFORE_BACKOFF
                && last.elapsed() < BACKOFF
            {
                continue;
            }
            due.push(pid);
        }
        let decode = |pid: &pids::Pid, d: Option<Vec<u8>>| d.and_then(|d| if d.len() >= pid.bytes { (pid.decode)(&d) } else { None });
        let mut read = Vec::new();
        let (together, alone): (Vec<_>, Vec<_>) = due.into_iter().partition(|p| self.batch && batchable(p));
        for group in together.chunks(BATCH) {
            let sizes: Vec<_> = group.iter().map(|p| (p.pid, p.bytes)).collect();
            let answers = elm.read_many(&sizes)?;
            for pid in group {
                let mine = answers.iter().filter(|(_, p, _)| *p == pid.pid).map(|(m, _, d)| (m.clone(), d.clone())).collect();
                read.push((*pid, decode(pid, elm::choose(mine))));
            }
        }
        for pid in alone {
            read.push((pid, decode(pid, elm.read_pid(pid.pid, false)?)));
        }
        for (pid, value) in read {
            self.profile.record(pid.key, value);
            let entry = self.fails.entry(pid.pid).or_insert((0, Instant::now()));
            entry.1 = Instant::now();
            match value {
                Some(v) => {
                    entry.0 = 0;
                    values.insert(pid.key.into(), json!(v));
                }
                None => {
                    entry.0 += 1;
                    if entry.0 == FAILS_BEFORE_BACKOFF {
                        eprintln!("carobd: {} stopped answering; asking every {}s", pid.key, BACKOFF.as_secs());
                    }
                }
            }
        }
        pids::derive(values);
        for key in ["boost_kpa", "torque_nm"] {
            if let Some(v) = values.get(key).and_then(Value::as_f64) {
                self.profile.record_range(key, v);
            }
        }
        self.profile.save(false);
        Ok(())
    }
}

/// Readings of a fixed length, which can share a request: boost (PID 70) varies by car.
fn batchable(pid: &pids::Pid) -> bool {
    pid.pid != 0x70
}

/// One connection: set the adapter up, find what the car supports, then read until it fails.
/// Reads the car until the link fails or carobd is stopped; `connected` says whether it got
/// as far as reading.
fn run(link: &Link, publisher: &Publisher, connected: &mut bool) -> Result<()> {
    let mut elm = elm::Elm::new(open(link)?);
    let identity = elm.init()?;
    let mut session = Session::start(&mut elm, None)?;
    *connected = true;
    eprintln!("carobd: {} on {}; reading {}", identity.adapter, session.protocol, session.names().join(", "));
    let mut trouble = session.check(&mut elm)?;
    if let Some(t) = trouble.as_ref().filter(|t| t.mil) {
        eprintln!("carobd: check engine light on; codes {}", t.codes.join(" "));
    }
    let status = |session: &Session, trouble: &Option<Trouble>| {
        let mut event = json!({"state": "connected", "adapter": identity.adapter, "protocol": session.protocol,
                               "car": session.profile.car, "supported": session.names(),
                               "ranges": session.profile.ranges()});
        if let Some(t) = trouble {
            t.add_to(&mut event);
        }
        event
    };
    publisher.publish("obd", status(&session, &trouble));
    let mut values = Map::new();
    let mut last_slow: Option<Instant> = None;
    let mut last_status = Instant::now();
    let mut last_check = Instant::now();
    let mut changed = false;
    let result = loop {
        if STOP.load(std::sync::atomic::Ordering::Relaxed) || !publisher.wanted(IDLE_AFTER) {
            break Ok(());
        }
        // A change in the light goes out at once; otherwise with the ranges.
        if last_check.elapsed() >= CHECK_EVERY {
            last_check = Instant::now();
            match session.check(&mut elm) {
                Ok(now) if now != trouble => {
                    if let Some(t) = &now {
                        eprintln!("carobd: check engine light {}; codes {}", if t.mil { "on" } else { "off" }, t.codes.join(" "));
                    }
                    trouble = now;
                    changed = true;
                }
                Ok(_) => {}
                Err(e) => break Err(e),
            }
        }
        if changed || last_status.elapsed() >= RANGES_EVERY {
            publisher.publish("obd", status(&session, &trouble));
            last_status = Instant::now();
            changed = false;
        }
        let cycle = Instant::now();
        let slow = last_slow.is_none_or(|t| t.elapsed() >= SLOW_EVERY);
        if slow {
            last_slow = Some(Instant::now());
        }
        if let Err(e) = session.read(&mut elm, slow, &mut values) {
            break Err(e);
        }
        publisher.publish("engine", Value::Object(values.clone()));
        thread::sleep(CYCLE.saturating_sub(cycle.elapsed()));
    };
    // Whatever ended the connection, keep what was learned.
    session.profile.save(true);
    result
}
