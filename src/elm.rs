//! Talking to an ELM327-compatible adapter (OBDLink's STN chips included): text commands
//! ending in CR, answers ending in the `>` prompt.

use std::io::{ErrorKind, Read, Write};
use std::time::{Duration, Instant};

use anyhow::{Context, Result, bail};

/// How long a command may take. The first OBD request after `ATSP0` searches every protocol
/// and can take several seconds.
const SLOW: Duration = Duration::from_secs(12);
const NORMAL: Duration = Duration::from_secs(3);

pub struct Elm<T: Read + Write> {
    io: T,
    /// Hex digits of the CAN identifier that start each answer line once headers are on
    /// (3 for 11-bit, 8 for 29-bit); 0 with headers off.
    header_len: usize,
}

/// What the adapter says about itself after `init`.
#[derive(Debug, Default, Clone)]
pub struct Identity {
    pub adapter: String,
}

impl<T: Read + Write> Elm<T> {
    pub fn new(io: T) -> Self {
        Self { io, header_len: 0 }
    }

    /// Sends one command and returns the answer without echo and prompt. The transport's
    /// reads must time out (or return WouldBlock) so a silent adapter cannot hang this.
    pub fn command(&mut self, cmd: &str, limit: Duration) -> Result<String> {
        self.io.write_all(format!("{cmd}\r").as_bytes())?;
        self.io.flush()?;
        let start = Instant::now();
        let mut answer = Vec::new();
        let mut byte = [0u8; 256];
        loop {
            if start.elapsed() > limit {
                bail!("no answer to {cmd} within {limit:?}");
            }
            match self.io.read(&mut byte) {
                Ok(0) => bail!("the adapter closed the connection"),
                Ok(n) => {
                    answer.extend_from_slice(&byte[..n]);
                    if answer.contains(&b'>') {
                        break;
                    }
                }
                Err(e) if matches!(e.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut | ErrorKind::Interrupted) => {}
                Err(e) => return Err(e).context("reading from the adapter"),
            }
        }
        let text = String::from_utf8_lossy(&answer);
        let text = text.split('>').next().unwrap_or_default();
        // Drop the echo if it is still on, and the "SEARCHING..." the first request prints.
        let lines: Vec<&str> = text
            .split(['\r', '\n'])
            .map(str::trim)
            .filter(|l| !l.is_empty() && *l != cmd && !l.starts_with("SEARCHING"))
            .collect();
        Ok(lines.join("\n"))
    }

    /// Resets the adapter and sets it up for parsing: no echo, no line feeds, no spaces, no
    /// headers, any protocol. Then the first request makes it find the car's protocol.
    pub fn init(&mut self) -> Result<Identity> {
        // An adapter may greet a new connection with its banner and a prompt, as many do on
        // power-up; read that first, or every answer after it is one command late.
        self.drain();
        let reset = self.command("ATZ", NORMAL)?;
        self.drain();
        for cmd in ["ATE0", "ATL0", "ATS0", "ATH0", "ATSP0"] {
            let answer = self.command(cmd, NORMAL)?;
            if !answer.contains("OK") {
                bail!("{cmd} answered {answer:?}");
            }
        }
        // OBDLink's STN chips say what they are to STI; plain ELM327s answer "?", and some
        // clones "OK".
        let stn = self.command("STI", NORMAL).unwrap_or_default();
        let adapter = if stn.starts_with("STN") {
            stn
        } else {
            self.command("ATI", NORMAL).unwrap_or_default()
        };
        let adapter = if adapter.is_empty() { reset } else { adapter };
        Ok(Identity {
            adapter: adapter.lines().last().unwrap_or_default().to_owned(),
        })
    }

    /// Reads and drops whatever is waiting, until the line is quiet (one read timeout).
    fn drain(&mut self) {
        let mut buf = [0u8; 256];
        let start = Instant::now();
        while start.elapsed() < Duration::from_secs(2) {
            match self.io.read(&mut buf) {
                Ok(n) if n > 0 => continue,
                _ => break,
            }
        }
    }

    /// Turns on headers on CAN, so every answer says which module sent it. Several modules
    /// answer a broadcast request, some for PIDs that are not really theirs: one car's
    /// transmission reports engine load as 0 next to the engine's real value, which made the
    /// reading flicker when its answer came first. Returns whether answers are now labelled.
    pub fn label_modules(&mut self, protocol: &str) -> bool {
        let len = if protocol.contains("CAN 11") {
            3
        } else if protocol.contains("CAN 29") {
            8
        } else {
            return false;
        };
        if !self.command("ATH1", NORMAL).is_ok_and(|a| a.contains("OK")) {
            return false;
        }
        self.header_len = len;
        true
    }

    /// Back to unlabelled answers.
    pub fn unlabel_modules(&mut self) {
        let _ = self.command("ATH0", NORMAL);
        self.header_len = 0;
    }

    /// The protocol the adapter settled on, after the first request.
    pub fn protocol(&mut self) -> String {
        self.command("ATDP", NORMAL).unwrap_or_default()
    }

    /// A mode 01 request: the data bytes after `41 <pid>`, or None when the car does not
    /// answer it. With several ECUs answering, the first answer wins.
    pub fn read_pid(&mut self, pid: u8, first: bool) -> Result<Option<Vec<u8>>> {
        Ok(choose(self.read_pid_all(pid, first)?))
    }

    /// The car's VIN (mode 09 PID 02), to tell cars apart; None when it does not say.
    pub fn read_vin(&mut self) -> Result<Option<String>> {
        let answer = self.command("0902", SLOW)?;
        Ok(choose(parse_response(&answer, 0x49, 0x02, self.header_len)).and_then(|data| vin(&data)))
    }

    /// Every module's answer to a mode 01 request, as (module, data); the module is its CAN
    /// identifier, or empty with headers off.
    pub fn read_pid_all(&mut self, pid: u8, first: bool) -> Result<Vec<(String, Vec<u8>)>> {
        let answer = self.command(&format!("01{pid:02X}"), if first { SLOW } else { NORMAL })?;
        Ok(parse_answers(&answer, pid, self.header_len))
    }

    /// Several readings in one request (CAN takes up to six), as (module, PID, data). `sizes`
    /// gives each PID's answer length, to split the answer; ask only PIDs of a fixed length.
    pub fn read_many(&mut self, sizes: &[(u8, usize)]) -> Result<Vec<(String, u8, Vec<u8>)>> {
        let request: String = sizes.iter().map(|(p, _)| format!("{p:02X}")).collect();
        let answer = self.command(&format!("01{request}"), NORMAL)?;
        Ok(parse_many(&answer, sizes, self.header_len))
    }

    /// Whether any module has the check engine light on, and how many codes they store (mode
    /// 01 PID 01); None when no module answers.
    pub fn read_status(&mut self) -> Result<Option<(bool, u32)>> {
        Ok(status(&self.read_pid_all(0x01, false)?))
    }

    /// Every module's trouble codes in `mode`: 03 for stored codes, 07 for pending ones.
    pub fn read_codes(&mut self, mode: u8, can: bool) -> Result<Vec<String>> {
        let answer = self.command(&format!("{mode:02X}"), NORMAL)?;
        Ok(parse_codes(&answer, mode, can, self.header_len))
    }
}

/// Every module's answer to a request for several PIDs: `41`, then each PID it has, followed
/// by its data. A module answers only the PIDs it supports, in any order; an unknown PID or a
/// short answer ends that module's list.
pub fn parse_many(answer: &str, sizes: &[(u8, usize)], header_len: usize) -> Vec<(String, u8, Vec<u8>)> {
    let mut out = Vec::new();
    for (module, payload) in responses(answer, header_len) {
        if payload.first() != Some(&0x41) {
            continue;
        }
        let mut i = 1;
        while i < payload.len() {
            let pid = payload[i];
            let Some(&(_, size)) = sizes.iter().find(|(p, _)| *p == pid) else { break };
            let Some(data) = payload.get(i + 1..i + 1 + size) else { break };
            out.push((module.clone(), pid, data.to_vec()));
            i += 1 + size;
        }
    }
    out
}

/// The light and code count from every module's answer to `01 01`: the light is on when any
/// module has it on, and the counts add up.
pub fn status(answers: &[(String, Vec<u8>)]) -> Option<(bool, u32)> {
    let answers: Vec<_> = answers.iter().filter(|(_, d)| !d.is_empty()).collect();
    if answers.is_empty() {
        return None;
    }
    let mil = answers.iter().any(|(_, d)| d[0] & 0x80 != 0);
    let count = answers.iter().map(|(_, d)| (d[0] & 0x7F) as u32).sum();
    Some((mil, count))
}

/// A trouble code from its two bytes: P0171 for 01 71.
pub fn dtc(a: u8, b: u8) -> String {
    format!("{}{}{:X}{:02X}", ['P', 'C', 'B', 'U'][(a >> 6) as usize], (a >> 4) & 3, a & 0x0F, b)
}

/// The trouble codes in every module's answer to mode 03 or 07, each once. On CAN a count
/// byte comes first; other protocols send the codes alone, padded with 0000.
pub fn parse_codes(answer: &str, mode: u8, can: bool, header_len: usize) -> Vec<String> {
    let mut codes = Vec::new();
    for (_, payload) in responses(answer, header_len) {
        if payload.first() != Some(&(mode + 0x40)) {
            continue;
        }
        let body = &payload[if can { 2 } else { 1 }.min(payload.len())..];
        for pair in body.chunks_exact(2) {
            let code = dtc(pair[0], pair[1]);
            if pair != [0, 0] && !codes.contains(&code) {
                codes.push(code);
            }
        }
    }
    codes
}

/// The engine ECU answers from 7E8 (11-bit CAN) or 18DAF110 (29-bit); when it answers, its
/// value wins. Otherwise the lowest module address, which is how the standard numbers the
/// emission-related ECUs.
pub fn choose(mut answers: Vec<(String, Vec<u8>)>) -> Option<Vec<u8>> {
    if let Some(i) = answers.iter().position(|(m, _)| m == "7E8" || m == "18DAF110") {
        return Some(answers.swap_remove(i).1);
    }
    answers.sort_by(|a, b| a.0.cmp(&b.0));
    answers.into_iter().next().map(|(_, d)| d)
}

fn hex_bytes(hex: &str) -> Option<Vec<u8>> {
    if !hex.len().is_multiple_of(2) {
        return None;
    }
    (0..hex.len() / 2).map(|i| u8::from_str_radix(&hex[i * 2..i * 2 + 2], 16).ok()).collect()
}

/// Every module's answer to `01 <pid>`, as (module, data after `41 <pid>`).
///
/// Answers longer than one CAN frame (boost pressure, PID 70) come in pieces (ISO 15765-2):
/// with headers on, `7E8 10 0C 41 70 ...` (first frame: 12 bytes in all) then `7E8 21 ...`
/// (the next piece); with headers off the adapter prints the length, then numbered pieces:
/// `00C`, `0: 41 70 ...`, `1: ...`. Both are put back together here.
pub fn parse_answers(answer: &str, pid: u8, header_len: usize) -> Vec<(String, Vec<u8>)> {
    parse_response(answer, 0x41, pid, header_len)
}

/// Every module's answer to a request in any service: `reply` is the service plus 0x40 (0x41
/// for mode 01, 0x49 for mode 09).
pub fn parse_response(answer: &str, reply: u8, pid: u8, header_len: usize) -> Vec<(String, Vec<u8>)> {
    responses(answer, header_len)
        .into_iter()
        .filter(|(_, p)| p.len() >= 2 && p[0] == reply && p[1] == pid)
        .map(|(m, p)| (m, p[2..].to_vec()))
        .collect()
}

/// Every module's whole answer, put back together, as (module, bytes from the service byte
/// on).
fn responses(answer: &str, header_len: usize) -> Vec<(String, Vec<u8>)> {
    // Per module: the bytes so far and how many the whole answer has.
    let mut pieces: Vec<(String, Vec<u8>, usize)> = Vec::new();
    let mut numbered: (Vec<u8>, usize) = (Vec::new(), 0);
    let mut payloads: Vec<(String, Vec<u8>)> = Vec::new();
    for line in answer.lines() {
        let compact: String = line.chars().filter(|c| !c.is_whitespace()).collect::<String>().to_ascii_uppercase();
        if header_len == 0 {
            if let Some((index, rest)) = compact.split_once(':') {
                if index.len() == 1 && index.chars().all(|c| c.is_ascii_hexdigit())
                    && let Some(bytes) = hex_bytes(rest)
                {
                    numbered.0.extend(bytes);
                }
                continue;
            }
            if compact.len() == 3 && compact.chars().all(|c| c.is_ascii_hexdigit()) {
                numbered.1 = usize::from_str_radix(&compact, 16).unwrap_or(0);
                continue;
            }
            if let Some(bytes) = hex_bytes(&compact) {
                payloads.push((String::new(), bytes));
            }
            continue;
        }
        if compact.len() < header_len + 2 || !compact.chars().all(|c| c.is_ascii_hexdigit()) {
            continue;
        }
        let module = compact[..header_len].to_owned();
        let Some(frame) = hex_bytes(&compact[header_len..]) else { continue };
        let pci = frame[0];
        match pci >> 4 {
            // A single frame: its length, then the answer.
            0 => {
                let len = (pci & 0x0F) as usize;
                payloads.push((module, frame[1..].iter().take(len).copied().collect()));
            }
            // A first frame: a 12-bit length, then the start of the answer.
            1 if frame.len() >= 2 => {
                let len = (((pci & 0x0F) as usize) << 8) | frame[1] as usize;
                pieces.retain(|(m, _, _)| *m != module);
                pieces.push((module, frame[2..].to_vec(), len));
            }
            // The next piece of a module's answer.
            2 => {
                if let Some(entry) = pieces.iter_mut().find(|(m, _, _)| *m == module) {
                    entry.1.extend_from_slice(&frame[1..]);
                }
            }
            _ => {}
        }
    }
    for (module, mut bytes, len) in pieces {
        if bytes.len() >= len {
            bytes.truncate(len);
            payloads.push((module, bytes));
        }
    }
    if numbered.1 > 0 && numbered.0.len() >= numbered.1 {
        numbered.0.truncate(numbered.1);
        payloads.push((String::new(), numbered.0));
    }
    payloads
}

/// The VIN in a mode 09 PID 02 answer: a count byte, then 17 characters (some cars pad with
/// zero bytes first).
pub fn vin(data: &[u8]) -> Option<String> {
    let text: String = data.iter().skip(1).filter(|b| b.is_ascii_alphanumeric()).map(|&b| b as char).collect();
    (text.len() >= 17).then(|| text[text.len() - 17..].to_owned())
}

/// The answer to a request without headers, as tests write it.
#[cfg(test)]
pub fn parse_mode01(answer: &str, pid: u8) -> Option<Vec<u8>> {
    choose(parse_answers(answer, pid, 0))
}

#[cfg(test)]
mod tests {
    use super::*;

    // Engine load from the engine (7E8) and the transmission (7E9), in either order, as
    // a real car answered: the engine's value wins.
    #[test]
    fn prefers_the_engine_module() {
        for answer in ["7E803410438\n7E903410400", "7E903410400\n7E803410438"] {
            let all = parse_answers(answer, 0x04, 3);
            assert_eq!(all.len(), 2);
            assert_eq!(choose(all), Some(vec![0x38]));
        }
        // Only the transmission answers: its value is used.
        assert_eq!(choose(parse_answers("7E904410511AB", 0x05, 3)), Some(vec![0x11, 0xAB]));
        // 29-bit identifiers.
        assert_eq!(choose(parse_answers("18DAF11903410400\n18DAF11003410438", 0x04, 8)), Some(vec![0x38]));
        // With spaces, as the adapter prints them by default.
        assert_eq!(parse_answers("7E8 03 41 04 38", 0x04, 3), vec![("7E8".into(), vec![0x38])]);
    }

    #[test]
    fn reads_a_vin() {
        // 20 bytes: 49 02 01 and 17 characters, in three CAN frames.
        let answer = "7E8 10 14 49 02 01 56 46 33\n7E8 21 53 49 4D 55 4C 41 54\n7E8 22 4F 52 30 30 30 30 31";
        let data = choose(parse_response(answer, 0x49, 0x02, 3)).unwrap();
        assert_eq!(vin(&data).as_deref(), Some("VF3SIMULATOR00001"));
        assert_eq!(vin(&[0x01, 0x00, 0x00, b'A']), None);
    }

    // Boost pressure (PID 70) from a real car: two CAN frames.
    #[test]
    fn reassembles_long_answers() {
        let with_headers = "7E8 10 0C 41 70 07 0C B9 0C\n7E8 21 9A 00 00 00 00 02 0C";
        let data = vec![0x07, 0x0C, 0xB9, 0x0C, 0x9A, 0x00, 0x00, 0x00, 0x00, 0x02];
        assert_eq!(parse_answers(with_headers, 0x70, 3), vec![("7E8".into(), data.clone())]);
        let without = "00C\n0: 41 70 07 0C B9 0C\n1: 9A 00 00 00 00 02 0C";
        assert_eq!(parse_answers(without, 0x70, 0), vec![(String::new(), data)]);
        // A first frame whose second piece never came is dropped.
        assert!(parse_answers("7E8 10 0C 41 70 07 0C B9 0C", 0x70, 3).is_empty());
    }

    #[test]
    fn reads_trouble_codes() {
        // No codes, from the engine and the transmission, as a real car answered.
        assert!(parse_codes("7E8024300\n7E9024300", 0x03, true, 3).is_empty());
        // Two codes from the engine, one from the transmission and the engine's again.
        let answer = "7E8 06 43 02 01 71 03 00\n7E9 06 43 02 07 00 01 71";
        assert_eq!(parse_codes(answer, 0x03, true, 3), ["P0171", "P0300", "P0700"]);
        // Four codes take two CAN frames.
        let long = "7E8 10 0A 43 04 01 71 03 00\n7E8 21 C1 23 41 00 00 00";
        assert_eq!(parse_codes(long, 0x03, true, 3), ["P0171", "P0300", "U0123", "C0100"]);
        // Older protocols: no count byte, padded with 0000.
        assert_eq!(parse_codes("43 01 71 00 00 00 00", 0x03, false, 0), ["P0171"]);
        // Pending codes answer as 47.
        assert_eq!(parse_codes("7E8 04 47 01 04 20", 0x07, true, 3), ["P0420"]);
        assert!(parse_codes("NO DATA", 0x07, true, 3).is_empty());
        assert_eq!(dtc(0x91, 0x23), "B1123");
    }

    #[test]
    fn reads_several_at_once() {
        let sizes = [(0x0C, 2), (0x0D, 1), (0x04, 1), (0x11, 1), (0x0B, 1)];
        // The engine answers all five in two CAN frames; the transmission only load and speed.
        let answer = "7E8 10 0C 41 0C 0C EC 0D 00\n7E8 21 04 4B 11 24 0B 32 00\n7E9 05 41 04 00 0D 00";
        let all = parse_many(answer, &sizes, 3);
        let engine: Vec<_> = all.iter().filter(|(m, _, _)| m == "7E8").map(|(_, p, d)| (*p, d.clone())).collect();
        assert_eq!(engine, vec![(0x0C, vec![0x0C, 0xEC]), (0x0D, vec![0]), (0x04, vec![0x4B]), (0x11, vec![0x24]), (0x0B, vec![0x32])]);
        assert_eq!(all.iter().filter(|(m, _, _)| m == "7E9").count(), 2);
        // The engine's load wins over the transmission's 0.
        let load: Vec<_> = all.iter().filter(|(_, p, _)| *p == 0x04).map(|(m, _, d)| (m.clone(), d.clone())).collect();
        assert_eq!(choose(load), Some(vec![0x4B]));
        // Headers off, numbered pieces.
        let without = "00C\n0: 41 0C 0C EC 0D 00\n1: 04 4B 11 24 0B 32 00";
        assert_eq!(parse_many(without, &sizes, 0).len(), 5);
        // A PID it was not asked for ends the list rather than misreading the rest.
        assert_eq!(parse_many("7E8 06 41 0D 00 5C 50 00", &sizes, 3).len(), 1);
        assert!(parse_many("NO DATA", &sizes, 3).is_empty());
    }

    #[test]
    fn reads_the_light() {
        // Off in both modules, as a real car answered.
        let off = parse_answers("7E8 06 41 01 00 07 E5 00\n7E9 06 41 01 00 04 00 00", 0x01, 3);
        assert_eq!(status(&off), Some((false, 0)));
        // On in the engine with two codes, one more in the transmission.
        let on = parse_answers("7E8 06 41 01 82 07 E5 00\n7E9 06 41 01 01 04 00 00", 0x01, 3);
        assert_eq!(status(&on), Some((true, 3)));
        assert_eq!(status(&[]), None);
    }

    #[test]
    fn parses_answers() {
        assert_eq!(parse_mode01("410C1AF8", 0x0C), Some(vec![0x1A, 0xF8]));
        assert_eq!(parse_mode01("41 0C 1A F8", 0x0C), Some(vec![0x1A, 0xF8]));
        // Two ECUs; the first that answers the PID wins.
        assert_eq!(parse_mode01("7E8 03 41 0D 32\n410D32", 0x0D), Some(vec![0x32]));
        assert_eq!(parse_mode01("NO DATA", 0x5C), None);
        assert_eq!(parse_mode01("?", 0x5C), None);
        assert_eq!(parse_mode01("410D32", 0x0C), None);
    }

    /// A scripted adapter: answers each command from a list, with echo on until ATE0.
    struct Script {
        answers: Vec<(&'static str, &'static str)>,
        out: Vec<u8>,
        echo: bool,
    }

    impl Read for Script {
        fn read(&mut self, buf: &mut [u8]) -> std::io::Result<usize> {
            let n = self.out.len().min(buf.len());
            buf[..n].copy_from_slice(&self.out[..n]);
            self.out.drain(..n);
            if n == 0 {
                return Err(ErrorKind::WouldBlock.into());
            }
            Ok(n)
        }
    }

    impl Write for Script {
        fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
            let cmd = String::from_utf8_lossy(buf).trim().to_owned();
            let answer = self.answers.iter().find(|(c, _)| *c == cmd).map_or("?", |(_, a)| *a);
            if self.echo {
                self.out.extend_from_slice(format!("{cmd}\r").as_bytes());
            }
            if cmd == "ATE0" {
                self.echo = false;
            }
            self.out.extend_from_slice(format!("{answer}\r\r>").as_bytes());
            Ok(buf.len())
        }
        fn flush(&mut self) -> std::io::Result<()> {
            Ok(())
        }
    }

    #[test]
    fn init_and_read() {
        let script = Script {
            answers: vec![
                ("ATZ", "\r\rELM327 v1.4b"),
                ("ATE0", "OK"),
                ("ATL0", "OK"),
                ("ATS0", "OK"),
                ("ATH0", "OK"),
                ("ATSP0", "OK"),
                ("ATI", "STN2255 v5.6.19"),
                ("010C", "SEARCHING...\r410C1AF8"),
                ("ATDP", "AUTO, ISO 15765-4 (CAN 11/500)"),
            ],
            // A banner and prompt already waiting, as an adapter sends on connect.
            out: b"ELM327 v1.4b\r\r>".to_vec(),
            echo: true,
        };
        let mut elm = Elm::new(script);
        let id = elm.init().unwrap();
        assert_eq!(id.adapter, "STN2255 v5.6.19");
        assert_eq!(elm.read_pid(0x0C, true).unwrap(), Some(vec![0x1A, 0xF8]));
        assert_eq!(elm.protocol(), "AUTO, ISO 15765-4 (CAN 11/500)");
        assert_eq!(elm.read_pid(0x5C, false).unwrap(), None);
    }

    #[test]
    fn names_a_clone_that_says_ok_to_sti() {
        let script = Script {
            answers: vec![
                ("ATZ", "ELM327 v2.1"),
                ("ATE0", "OK"),
                ("ATL0", "OK"),
                ("ATS0", "OK"),
                ("ATH0", "OK"),
                ("ATSP0", "OK"),
                ("STI", "OK"),
                ("ATI", "ELM327 v2.1"),
            ],
            out: Vec::new(),
            echo: true,
        };
        assert_eq!(Elm::new(script).init().unwrap().adapter, "ELM327 v2.1");
    }
}
