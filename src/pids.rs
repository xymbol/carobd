//! The OBD-II readings carobd asks for (SAE J1979, mode 01), and how to decode them. Every
//! reading is metric by the standard: km/h, °C, volts, percent.

pub struct Pid {
    pub pid: u8,
    /// The field name in the `engine` event.
    pub key: &'static str,
    pub bytes: usize,
    /// Read every cycle; the rest every couple of seconds.
    pub fast: bool,
    /// None when the answer says the value is not there (a support bit unset).
    pub decode: fn(&[u8]) -> Option<f64>,
}

fn percent(d: &[u8]) -> Option<f64> {
    Some((d[0] as f64 * 100.0 / 255.0).round())
}

fn celsius(d: &[u8]) -> Option<f64> {
    Some(d[0] as f64 - 40.0)
}

fn word(d: &[u8], at: usize) -> f64 {
    d[at] as f64 * 256.0 + d[at + 1] as f64
}

/// PID 70, boost pressure control: a byte of support bits, then commanded and measured boost
/// for turbo A and B, absolute, in 1/32 kPa. Turbo A's sensor when it has one.
fn boost_sensor(d: &[u8]) -> Option<f64> {
    (d[0] & 0x02 != 0).then(|| (word(d, 3) / 32.0 * 10.0).round() / 10.0)
}

pub const PIDS: [Pid; 14] = [
    Pid { pid: 0x0C, key: "rpm", bytes: 2, fast: true, decode: |d| Some((word(d, 0) / 4.0).round()) },
    Pid { pid: 0x0D, key: "speed_kmh", bytes: 1, fast: true, decode: |d| Some(d[0] as f64) },
    Pid { pid: 0x04, key: "load_pct", bytes: 1, fast: true, decode: percent },
    Pid { pid: 0x11, key: "throttle_pct", bytes: 1, fast: true, decode: percent },
    Pid { pid: 0x70, key: "boost_sensor_kpa", bytes: 5, fast: true, decode: boost_sensor },
    // Manifold pressure is fast only on cars without a boost sensor (see Session::read).
    Pid { pid: 0x0B, key: "map_kpa", bytes: 1, fast: true, decode: |d| Some(d[0] as f64) },
    Pid { pid: 0x62, key: "torque_pct", bytes: 1, fast: true, decode: |d| Some(d[0] as f64 - 125.0) },
    Pid { pid: 0x63, key: "torque_ref_nm", bytes: 2, fast: false, decode: |d| Some(word(d, 0)) },
    Pid { pid: 0x33, key: "baro_kpa", bytes: 1, fast: false, decode: |d| Some(d[0] as f64) },
    Pid { pid: 0x05, key: "coolant_c", bytes: 1, fast: false, decode: celsius },
    Pid { pid: 0x5C, key: "oil_c", bytes: 1, fast: false, decode: celsius },
    Pid { pid: 0x0F, key: "intake_c", bytes: 1, fast: false, decode: celsius },
    Pid {
        pid: 0x42,
        key: "battery_v",
        bytes: 2,
        fast: false,
        decode: |d| Some((word(d, 0) / 100.0).round() / 10.0),
    },
    Pid { pid: 0x2F, key: "fuel_pct", bytes: 1, fast: false, decode: percent },
];

/// Values worked out from others: boost as gauge pressure (the boost sensor, or manifold
/// pressure on cars without one, minus barometric), and torque in Nm (percent of the
/// engine's reference torque). Removed again when their sources go.
pub fn derive(values: &mut serde_json::Map<String, serde_json::Value>) {
    let get = |k: &str| values.get(k).and_then(serde_json::Value::as_f64);
    let boost = get("boost_sensor_kpa")
        .or(get("map_kpa"))
        .zip(get("baro_kpa"))
        .map(|(absolute, baro)| ((absolute - baro) * 10.0).round() / 10.0);
    let torque = get("torque_pct").zip(get("torque_ref_nm")).map(|(pct, nm)| (pct / 100.0 * nm).round());
    for (key, value) in [("boost_kpa", boost), ("torque_nm", torque)] {
        match value {
            Some(v) => values.insert(key.into(), serde_json::json!(v)),
            None => values.remove(key),
        };
    }
}

/// The PIDs a "supported PIDs" answer (mode 01 PID 0x00, 0x20, 0x40) marks as supported: four
/// bytes, the most significant bit for PID base + 1.
pub fn supported(base: u8, bitmap: &[u8]) -> Vec<u8> {
    let mut pids = Vec::new();
    for (i, byte) in bitmap.iter().take(4).enumerate() {
        for bit in 0..8 {
            if byte & (0x80 >> bit) != 0 {
                pids.push(base + 1 + (i * 8 + bit) as u8);
            }
        }
    }
    pids
}

/// The bitmap for `supported`'s inverse: which of `pids` fall in base + 1 to base + 32, plus
/// the next range's own query when anything lies beyond it.
pub fn bitmap(base: u8, pids: &[u8]) -> [u8; 4] {
    let mut out = [0u8; 4];
    for &pid in pids {
        if pid > base && pid as u16 <= base as u16 + 32 {
            let n = (pid - base - 1) as usize;
            out[n / 8] |= 0x80 >> (n % 8);
        }
    }
    let next = base as u16 + 32;
    if pids.iter().any(|&p| p as u16 > next) && next <= 0xE0 {
        out[3] |= 0x01;
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn decode(pid: u8, data: &[u8]) -> f64 {
        (PIDS.iter().find(|p| p.pid == pid).unwrap().decode)(data).unwrap()
    }

    // Worked examples in the style of the J1979 tables.
    #[test]
    fn decodes() {
        assert_eq!(decode(0x0C, &[0x1A, 0xF8]), 1726.0);
        assert_eq!(decode(0x0D, &[0x32]), 50.0);
        assert_eq!(decode(0x05, &[0x7B]), 83.0);
        assert_eq!(decode(0x42, &[0x37, 0x14]), 14.1);
        assert_eq!(decode(0x2F, &[0x80]), 50.0);
        assert_eq!(decode(0x04, &[0xFF]), 100.0);
        assert_eq!(decode(0x0B, &[0x1A]), 26.0);
        assert_eq!(decode(0x62, &[0x96]), 25.0);
        assert_eq!(decode(0x63, &[0x00, 0xCD]), 205.0);
    }

    // A real car idling: sensor 100.8 kPa absolute, barometric 101 kPa.
    #[test]
    fn boost_and_torque() {
        let sensor = [0x07, 0x0C, 0xB9, 0x0C, 0x9A, 0x00, 0x00, 0x00, 0x00, 0x02];
        assert_eq!(decode(0x70, &sensor), 100.8);
        // No sensor for turbo A: nothing.
        assert_eq!((PIDS.iter().find(|p| p.pid == 0x70).unwrap().decode)(&[0x01, 0, 0, 0, 0]), None);
        let mut v = serde_json::Map::new();
        v.insert("boost_sensor_kpa".into(), 100.8.into());
        v.insert("map_kpa".into(), 26.0.into());
        v.insert("baro_kpa".into(), 101.0.into());
        v.insert("torque_pct".into(), 25.0.into());
        v.insert("torque_ref_nm".into(), 205.0.into());
        derive(&mut v);
        assert_eq!(v["boost_kpa"], -0.2);
        assert_eq!(v["torque_nm"], 51.0);
        // Without a boost sensor, manifold pressure: idle vacuum.
        v.remove("boost_sensor_kpa");
        derive(&mut v);
        assert_eq!(v["boost_kpa"], -75.0);
        v.remove("baro_kpa");
        derive(&mut v);
        assert!(!v.contains_key("boost_kpa"));
    }

    #[test]
    fn supported_bitmaps_round_trip() {
        // A typical petrol car's first range: 01 to 20.
        assert_eq!(supported(0x00, &[0xBE, 0x1F, 0xA8, 0x13]),
            vec![0x01, 0x03, 0x04, 0x05, 0x06, 0x07, 0x0C, 0x0D, 0x0E, 0x0F, 0x10, 0x11, 0x13, 0x15, 0x1C, 0x1F, 0x20]);
        let pids = [0x04, 0x05, 0x0C, 0x0D, 0x0F, 0x11, 0x2F, 0x42, 0x5C];
        let first = bitmap(0x00, &pids);
        assert!(supported(0x00, &first).contains(&0x20));
        let mut back: Vec<u8> = [0x00u8, 0x20, 0x40]
            .iter()
            .flat_map(|&b| supported(b, &bitmap(b, &pids)))
            .filter(|p| p % 0x20 != 0)
            .collect();
        back.sort();
        assert_eq!(back, pids);
    }
}
