//! A stand-in for an ELM327 adapter in a running car, on a TCP port, so the reader and the apps
//! can be exercised at a desk. It answers the AT commands carobd sends and mode 01 for the
//! PIDs it supports, from a made-up drive: idle, a pull through the gears, cruising, braking.

use std::io::{BufRead, BufReader, Write};
use std::net::{TcpListener, TcpStream};
use std::thread;
use std::time::Instant;

use crate::pids;

pub struct Options {
    pub listen: String,
    /// PIDs the made-up car does not support, as many real ones do not (oil temperature).
    pub without: Vec<u8>,
    /// Stored trouble codes, as two bytes each; any lights the check engine light.
    pub codes: Vec<[u8; 2]>,
}

/// A trouble code's two bytes: 01 71 for P0171.
pub fn code_bytes(code: &str) -> Option<[u8; 2]> {
    let code = code.trim().to_ascii_uppercase();
    let system = "PCBU".find(code.chars().next()?)? as u8;
    let digits = code.get(1..)?;
    if digits.len() != 4 {
        return None;
    }
    let first = digits[..1].parse::<u8>().ok().filter(|d| *d < 4)?;
    let rest = u16::from_str_radix(&digits[1..], 16).ok()?;
    Some([(system << 6) | (first << 4) | (rest >> 8) as u8, rest as u8])
}

pub fn run(options: Options) -> anyhow::Result<()> {
    let listener = TcpListener::bind(&options.listen)?;
    eprintln!("carobd sim: an ELM327 on {}", options.listen);
    // The monitor status (01) says whether the check engine light is on.
    let supported: Vec<u8> = std::iter::once(0x01)
        .chain(pids::PIDS.iter().map(|p| p.pid))
        .filter(|p| !options.without.contains(p))
        .collect();
    let codes = options.codes;
    let started = Instant::now();
    for stream in listener.incoming() {
        let stream = stream?;
        let supported = supported.clone();
        let codes = codes.clone();
        thread::spawn(move || {
            let peer = stream.peer_addr().map(|a| a.to_string()).unwrap_or_default();
            eprintln!("carobd sim: {peer} connected");
            let _ = serve(stream, &supported, &codes, started);
            eprintln!("carobd sim: {peer} gone");
        });
    }
    Ok(())
}

struct Adapter {
    echo: bool,
    spaces: bool,
    searched: bool,
    /// ATH1: answers carry the module's CAN identifier and are split into frames.
    headers: bool,
    codes: Vec<[u8; 2]>,
}

fn serve(stream: TcpStream, supported: &[u8], codes: &[[u8; 2]], started: Instant) -> std::io::Result<()> {
    stream.set_nodelay(true)?;
    let mut out = stream.try_clone()?;
    let mut reader = BufReader::new(stream);
    let mut adapter = Adapter { echo: true, spaces: true, searched: false, headers: false, codes: codes.to_vec() };
    out.write_all(b"ELM327 v1.5\r\r>")?;
    let mut raw = Vec::new();
    loop {
        raw.clear();
        if reader.read_until(b'\r', &mut raw)? == 0 {
            return Ok(());
        }
        let cmd = String::from_utf8_lossy(&raw).trim().to_ascii_uppercase().replace(' ', "");
        if cmd.is_empty() {
            continue;
        }
        let answer = answer(&mut adapter, &cmd, supported, started.elapsed().as_secs_f64());
        let echo = if adapter.echo { format!("{cmd}\r") } else { String::new() };
        out.write_all(format!("{echo}{answer}\r\r>").as_bytes())?;
    }
}

fn answer(adapter: &mut Adapter, cmd: &str, supported: &[u8], t: f64) -> String {
    match cmd {
        "ATZ" => {
            adapter.echo = true;
            adapter.spaces = true;
            adapter.searched = false;
            adapter.headers = false;
            "\rELM327 v1.5".into()
        }
        "ATI" => "ELM327 v1.5 (carobd sim)".into(),
        "ATE0" => {
            adapter.echo = false;
            "OK".into()
        }
        "ATE1" => {
            adapter.echo = true;
            "OK".into()
        }
        "ATS0" => {
            adapter.spaces = false;
            "OK".into()
        }
        "ATS1" => {
            adapter.spaces = true;
            "OK".into()
        }
        "ATH1" => {
            adapter.headers = true;
            "OK".into()
        }
        "ATH0" => {
            adapter.headers = false;
            "OK".into()
        }
        "ATDP" => "AUTO, ISO 15765-4 (CAN 11/500)".into(),
        "ATRV" => "14.1V".into(),
        c if c.starts_with("AT") => "OK".into(),
        // Stored codes; never pending ones. On CAN a count byte comes first.
        "03" | "07" => {
            let codes = if cmd == "03" { adapter.codes.clone() } else { Vec::new() };
            let mut payload = vec![if cmd == "03" { 0x43 } else { 0x47 }, codes.len() as u8];
            payload.extend(codes.iter().flatten());
            frames(adapter, &payload).join("\r")
        }
        "0902" => {
            let mut payload = vec![0x49, 0x02, 0x01];
            payload.extend(b"VF3SIMULATOR00001");
            frames(adapter, &payload).join("\r")
        }
        // Several PIDs at once, as CAN allows: each one the car supports, then its data.
        c if c.len() > 4 && c.len() <= 14 && c.len() % 2 == 0 && c.starts_with("01") => {
            let Ok(asked) = (2..c.len()).step_by(2).map(|i| u8::from_str_radix(&c[i..i + 2], 16)).collect::<Result<Vec<_>, _>>()
            else {
                return "?".into();
            };
            let mut all = vec![0x41];
            for pid in asked.into_iter().filter(|p| supported.contains(p) && *p != 0x01 && p % 0x20 != 0) {
                all.push(pid);
                all.extend(reading(pid, t));
            }
            adapter.searched = true;
            if all.len() == 1 { "NO DATA".into() } else { frames(adapter, &all).join("\r") }
        }
        c if c.len() == 4 && c.starts_with("01") => {
            let Ok(pid) = u8::from_str_radix(&c[2..], 16) else { return "?".into() };
            let data = if pid % 0x20 == 0 {
                Some(pids::bitmap(pid, supported).to_vec())
            } else if pid == 0x01 && supported.contains(&pid) {
                // The light and the code count, then readiness bytes as a petrol car sends them.
                let light = if adapter.codes.is_empty() { 0 } else { 0x80 };
                Some(vec![light | adapter.codes.len() as u8, 0x07, 0xE5, 0x00])
            } else if supported.contains(&pid) {
                Some(reading(pid, t))
            } else {
                None
            };
            let prefix = if adapter.searched { "" } else { "SEARCHING...\r" };
            adapter.searched = true;
            match data {
                None => format!("{prefix}NO DATA"),
                Some(bytes) => {
                    let mut all = vec![0x41, pid];
                    all.extend(bytes);
                    format!("{prefix}{}", frames(adapter, &all).join("\r"))
                }
            }
        }
        _ => "?".into(),
    }
}

/// An answer as the adapter prints it: one line, or, when it does not fit one CAN frame (7
/// bytes), a first frame and numbered pieces (ISO 15765-2), from the engine ECU (7E8).
fn frames(adapter: &Adapter, payload: &[u8]) -> Vec<String> {
    let sep = if adapter.spaces { " " } else { "" };
    let hex = |bytes: &[u8]| bytes.iter().map(|b| format!("{b:02X}")).collect::<Vec<_>>().join(sep);
    if payload.len() <= 7 {
        let mut frame = vec![payload.len() as u8];
        frame.extend(payload);
        return vec![if adapter.headers { format!("7E8{sep}{}", hex(&frame)) } else { hex(payload) }];
    }
    let mut chunks = vec![payload[..6].to_vec()];
    chunks.extend(payload[6..].chunks(7).map(<[u8]>::to_vec));
    if adapter.headers {
        let mut lines = Vec::new();
        for (i, chunk) in chunks.iter().enumerate() {
            let mut frame = if i == 0 { vec![0x10 | (payload.len() >> 8) as u8, payload.len() as u8] } else { vec![0x20 | (i % 16) as u8] };
            frame.extend(chunk);
            lines.push(format!("7E8{sep}{}", hex(&frame)));
        }
        lines
    } else {
        let mut lines = vec![format!("{:03X}", payload.len())];
        lines.extend(chunks.iter().enumerate().map(|(i, c)| format!("{i:X}:{sep}{}", hex(c))));
        lines
    }
}

/// The made-up car at time `t`: a 60 s loop of idle, a pull through five gears, cruising and
/// braking, warming up over the first minutes.
fn reading(pid: u8, t: f64) -> Vec<u8> {
    let phase = t % 60.0;
    let kmh = match phase {
        p if p < 8.0 => 0.0,
        p if p < 20.0 => (p - 8.0) * 9.0,
        p if p < 45.0 => 100.0 + 8.0 * ((p - 20.0) / 4.0).sin(),
        p => (60.0 - p) * 6.6,
    };
    let accelerating = (8.0..20.0).contains(&phase);
    let rpm_per_kmh = [0.0, 110.0, 70.0, 50.0, 38.0, 30.0];
    let gear = match kmh {
        k if k < 1.0 => 0,
        k if k < 25.0 => 1,
        k if k < 45.0 => 2,
        k if k < 65.0 => 3,
        k if k < 85.0 => 4,
        _ => 5,
    };
    let rpm = if gear == 0 { 780.0 + 20.0 * (t * 3.0).sin() } else { (kmh * rpm_per_kmh[gear]).max(1100.0) };
    let warm = 1.0 - (-t / 180.0).exp();
    let coolant = 25.0 + 65.0 * warm;
    let oil = 25.0 + 75.0 * (1.0 - (-t / 300.0).exp());
    let throttle = if accelerating { 70.0 } else if kmh > 1.0 { 18.0 } else { 0.0 };
    let load = if accelerating { 78.0 } else if kmh > 1.0 { 30.0 } else { 20.0 };
    // A small turbo petrol: vacuum at idle, about 1.2 bar of boost on the pull.
    let baro = 101.0;
    let manifold = if accelerating { 210.0 } else if kmh > 1.0 { 70.0 } else { 30.0 };
    let boost_abs = if accelerating { 222.0 } else if kmh > 1.0 { 105.0 } else { 100.8 };
    let torque_pct = if accelerating { 92.0 } else if kmh > 1.0 { 28.0 } else { 9.0 };
    let pct = |v: f64| (v * 255.0 / 100.0).round().clamp(0.0, 255.0) as u8;
    let temp = |c: f64| (c + 40.0).round().clamp(0.0, 255.0) as u8;
    match pid {
        0x0C => {
            let raw = (rpm * 4.0).round() as u16;
            raw.to_be_bytes().to_vec()
        }
        0x0D => vec![kmh.round().clamp(0.0, 255.0) as u8],
        0x04 => vec![pct(load)],
        0x11 => vec![pct(throttle)],
        0x05 => vec![temp(coolant)],
        0x5C => vec![temp(oil)],
        0x0F => vec![temp(28.0)],
        0x42 => (if rpm > 900.0 { 14100u16 } else { 13900 }).to_be_bytes().to_vec(),
        0x2F => vec![pct(62.0 - t / 120.0)],
        0x0B => vec![manifold as u8],
        0x33 => vec![baro as u8],
        0x62 => vec![(torque_pct + 125.0) as u8],
        0x63 => 205u16.to_be_bytes().to_vec(),
        0x70 => {
            // Support bits (commanded and measured for turbo A), commanded A, measured A, B
            // unused, then the control status byte.
            let commanded = ((boost_abs + 1.0) * 32.0) as u16;
            let measured = (boost_abs * 32.0) as u16;
            let mut d = vec![0x03];
            d.extend(commanded.to_be_bytes());
            d.extend(measured.to_be_bytes());
            d.extend([0, 0, 0, 0, 0x02]);
            d
        }
        _ => vec![0],
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn answers_like_an_adapter() {
        let mut a = Adapter { echo: true, spaces: true, searched: false, headers: false, codes: Vec::new() };
        let supported = [0x0C, 0x05];
        assert_eq!(answer(&mut a, "ATE0", &supported, 0.0), "OK");
        assert!(!a.echo);
        assert!(answer(&mut a, "010C", &supported, 0.0).starts_with("SEARCHING...\r41 0C "));
        assert!(answer(&mut a, "010C", &supported, 0.0).starts_with("41 0C "));
        assert_eq!(answer(&mut a, "015C", &supported, 0.0), "NO DATA");
        assert_eq!(answer(&mut a, "ATS0", &supported, 0.0), "OK");
        // 0x05 and 0x0C in the first range.
        assert_eq!(answer(&mut a, "0100", &supported, 0.0), "410008100000");
        assert_eq!(answer(&mut a, "XYZ", &supported, 0.0), "?");
    }

    // Long answers come back in the shape the parser reads, with headers and without.
    #[test]
    fn splits_long_answers_into_frames() {
        let supported = [0x70];
        let mut a = Adapter { echo: false, spaces: true, searched: true, headers: true, codes: Vec::new() };
        let text = answer(&mut a, "0170", &supported, 0.0);
        assert!(text.starts_with("7E8 10 0C 41 70 03 "), "{text}");
        let parsed = crate::elm::parse_answers(&text.replace('\r', "\n"), 0x70, 3);
        assert_eq!(parsed.len(), 1);
        assert_eq!(parsed[0].1.len(), 10);
        a.headers = false;
        let text = answer(&mut a, "0170", &supported, 0.0);
        assert!(text.starts_with("00C\r0: 41 70"), "{text}");
        assert_eq!(crate::elm::parse_answers(&text.replace('\r', "\n"), 0x70, 0).len(), 1);
    }

    // Several readings in one request come back in the shape carobd reads.
    #[test]
    fn answers_several_at_once() {
        let mut a = Adapter { echo: false, spaces: true, searched: true, headers: true, codes: Vec::new() };
        let supported = [0x0C, 0x0D, 0x04];
        let text = answer(&mut a, "010C0D045C", &supported, 0.0).replace('\r', "\n");
        let sizes = [(0x0C, 2), (0x0D, 1), (0x04, 1), (0x5C, 1)];
        let pids: Vec<u8> = crate::elm::parse_many(&text, &sizes, 3).iter().map(|(_, p, _)| *p).collect();
        assert_eq!(pids, [0x0C, 0x0D, 0x04]);
        assert_eq!(answer(&mut a, "015C2F", &supported, 0.0), "NO DATA");
    }

    // The check engine light and codes come back in the shape carobd reads.
    #[test]
    fn lights_the_check_engine_light() {
        assert_eq!(code_bytes("P0171"), Some([0x01, 0x71]));
        assert_eq!(code_bytes("u0123"), Some([0xC1, 0x23]));
        assert_eq!(code_bytes("P5171"), None);
        assert_eq!(code_bytes("X0171"), None);
        let codes = vec![[0x01, 0x71], [0x03, 0x00], [0xC1, 0x23], [0x04, 0x20]];
        let mut a = Adapter { echo: false, spaces: true, searched: true, headers: true, codes };
        let supported = [0x01];
        let status = answer(&mut a, "0101", &supported, 0.0).replace('\r', "\n");
        assert_eq!(crate::elm::status(&crate::elm::parse_answers(&status, 0x01, 3)), Some((true, 4)));
        let stored = answer(&mut a, "03", &supported, 0.0).replace('\r', "\n");
        assert_eq!(crate::elm::parse_codes(&stored, 0x03, true, 3), ["P0171", "P0300", "U0123", "P0420"]);
        let pending = answer(&mut a, "07", &supported, 0.0).replace('\r', "\n");
        assert!(crate::elm::parse_codes(&pending, 0x07, true, 3).is_empty());
        a.headers = false;
        let stored = answer(&mut a, "03", &supported, 0.0).replace('\r', "\n");
        assert_eq!(crate::elm::parse_codes(&stored, 0x03, true, 0).len(), 4);
    }
}
