//! What carobd has learned about one car, kept between sessions: which readings answer, and
//! the range each has covered. Cars differ (one reports oil temperature, another does not; one
//! has 1.2 bar of boost, another none), so nothing here is written for a particular car: it
//! is all observed.

use std::collections::BTreeMap;
use std::path::PathBuf;
use std::time::{Duration, Instant};

use serde_json::{Map, Value, json};

/// After this many tries without a single answer, a reading is skipped (asked once a session).
pub const NEVER_AFTER: u64 = 20;
const SAVE_EVERY: Duration = Duration::from_secs(30);

#[derive(Debug, Default, Clone, PartialEq)]
pub struct Stats {
    pub tries: u64,
    pub answers: u64,
    pub min: Option<f64>,
    pub max: Option<f64>,
}

pub struct Profile {
    path: Option<PathBuf>,
    pub car: String,
    pub readings: BTreeMap<String, Stats>,
    saved: Instant,
    dirty: bool,
}

fn state_dir() -> PathBuf {
    std::env::var_os("XDG_STATE_HOME")
        .map(PathBuf::from)
        .or_else(|| std::env::var_os("HOME").map(|h| PathBuf::from(h).join(".local/state")))
        .unwrap_or_else(|| PathBuf::from("/tmp"))
        .join("carobd")
        .join("cars")
}

/// A file name for a car: its VIN, which is letters and digits only.
fn file_name(car: &str) -> String {
    let safe: String = car.chars().filter(|c| c.is_ascii_alphanumeric()).collect();
    format!("{}.json", if safe.is_empty() { "unknown" } else { &safe })
}

impl Profile {
    /// The profile for `car`, from disk when there is one. `dir` overrides the state
    /// directory (tests).
    pub fn load(car: &str, dir: Option<PathBuf>) -> Self {
        let path = dir.unwrap_or_else(state_dir).join(file_name(car));
        let mut readings = BTreeMap::new();
        if let Ok(text) = std::fs::read_to_string(&path)
            && let Ok(Value::Object(root)) = serde_json::from_str::<Value>(&text)
            && let Some(Value::Object(saved)) = root.get("readings")
        {
            for (key, v) in saved {
                readings.insert(
                    key.clone(),
                    Stats {
                        tries: v["tries"].as_u64().unwrap_or(0),
                        answers: v["answers"].as_u64().unwrap_or(0),
                        min: v["min"].as_f64(),
                        max: v["max"].as_f64(),
                    },
                );
            }
        }
        Self { path: Some(path), car: car.to_owned(), readings, saved: Instant::now(), dirty: false }
    }

    /// One try at a reading: its value, or None when the car did not answer.
    pub fn record(&mut self, key: &str, value: Option<f64>) {
        let s = self.readings.entry(key.to_owned()).or_default();
        s.tries += 1;
        if let Some(v) = value {
            s.answers += 1;
            s.min = Some(s.min.map_or(v, |m| m.min(v)));
            s.max = Some(s.max.map_or(v, |m| m.max(v)));
        }
        self.dirty = true;
    }

    /// A value worked out from others (boost, torque in Nm): its range only.
    pub fn record_range(&mut self, key: &str, value: f64) {
        let s = self.readings.entry(key.to_owned()).or_default();
        s.min = Some(s.min.map_or(value, |m| m.min(value)));
        s.max = Some(s.max.map_or(value, |m| m.max(value)));
        self.dirty = true;
    }

    /// Asked often enough, never answered: this car does not have it.
    pub fn never_answers(&self, key: &str) -> bool {
        self.readings.get(key).is_some_and(|s| s.tries >= NEVER_AFTER && s.answers == 0)
    }

    /// Learned ranges, `{key: [min, max]}`, for apps to size their gauges.
    pub fn ranges(&self) -> Value {
        let mut out = Map::new();
        for (key, s) in &self.readings {
            if let (Some(min), Some(max)) = (s.min, s.max) {
                out.insert(key.clone(), json!([min, max]));
            }
        }
        Value::Object(out)
    }

    /// Writes the profile when it changed and SAVE_EVERY has passed, or at once with `now`.
    pub fn save(&mut self, now: bool) {
        if !self.dirty || (!now && self.saved.elapsed() < SAVE_EVERY) {
            return;
        }
        let Some(path) = &self.path else { return };
        let mut readings = Map::new();
        for (key, s) in &self.readings {
            readings.insert(key.clone(), json!({"tries": s.tries, "answers": s.answers, "min": s.min, "max": s.max}));
        }
        let text = serde_json::to_string_pretty(&json!({"car": self.car, "readings": readings})).unwrap_or_default();
        if let Some(dir) = path.parent() {
            let _ = std::fs::create_dir_all(dir);
        }
        // Beside the file, then renamed: a crash never leaves half a profile.
        let tmp = path.with_extension("tmp");
        if std::fs::write(&tmp, text).is_ok() && std::fs::rename(&tmp, path).is_ok() {
            self.dirty = false;
            self.saved = Instant::now();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn learns_and_remembers() {
        let dir = std::env::temp_dir().join(format!("carobd-profile-{}", std::process::id()));
        let mut p = Profile::load("VF3TEST0000000001", Some(dir.clone()));
        for v in [850.0, 3200.0, 2100.0] {
            p.record("rpm", Some(v));
        }
        for _ in 0..NEVER_AFTER {
            p.record("oil_c", None);
        }
        p.record_range("boost_kpa", 118.0);
        p.record_range("boost_kpa", -0.2);
        assert!(p.never_answers("oil_c"));
        assert!(!p.never_answers("rpm"));
        assert!(!p.never_answers("fuel_pct"));
        assert_eq!(p.ranges()["rpm"], json!([850.0, 3200.0]));
        assert_eq!(p.ranges()["boost_kpa"], json!([-0.2, 118.0]));
        p.save(true);

        let again = Profile::load("VF3TEST0000000001", Some(dir.clone()));
        assert_eq!(again.readings["rpm"].tries, 3);
        assert!(again.never_answers("oil_c"));
        // Another car starts from nothing.
        assert!(Profile::load("JTDTEST0000000002", Some(dir.clone())).readings.is_empty());
        let _ = std::fs::remove_dir_all(&dir);
    }
}
