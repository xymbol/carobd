//! The socket apps read: one JSON object per line, as carscreen's events socket (carscreen
//! libs/events). A new client gets `hello`, then the latest `obd` and `engine` events, then
//! live ones. A client more than 256 lines behind is dropped.

use std::io::{Read, Write};
use std::os::unix::net::{UnixListener, UnixStream};
use std::path::{Path, PathBuf};
use std::sync::mpsc::{SyncSender, TrySendError, sync_channel};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use anyhow::{Context, Result, bail};
use serde_json::{Map, Value, json};

const BACKLOG: usize = 256;

#[derive(Default)]
struct Shared {
    clients: Vec<SyncSender<String>>,
    latest: Vec<(String, String)>,
    /// Apps connected now, and when the last one left.
    listening: usize,
    last_left: Option<Instant>,
}

pub struct Publisher {
    shared: Arc<Mutex<Shared>>,
    path: PathBuf,
}

pub fn default_path() -> PathBuf {
    let runtime = std::env::var_os("XDG_RUNTIME_DIR")
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from(format!("/run/user/{}", unsafe { libc::getuid() })));
    runtime.join("carscreen").join("obd.sock")
}

pub fn now() -> f64 {
    SystemTime::now().duration_since(UNIX_EPOCH).map_or(0.0, |d| d.as_secs_f64())
}

/// One event line: `event`, `t`, then `fields`.
pub fn line(kind: &str, fields: Value) -> String {
    let mut object = Map::new();
    object.insert("event".into(), kind.into());
    object.insert("t".into(), json!((now() * 1000.0).round() / 1000.0));
    if let Value::Object(fields) = fields {
        object.extend(fields);
    }
    let mut s = Value::Object(object).to_string();
    s.push('\n');
    s
}

impl Publisher {
    pub fn start(path: &Path) -> Result<Self> {
        if let Some(dir) = path.parent() {
            use std::os::unix::fs::DirBuilderExt;
            std::fs::DirBuilder::new().recursive(true).mode(0o700).create(dir)?;
        }
        if let Ok(meta) = std::fs::symlink_metadata(path) {
            use std::os::unix::fs::FileTypeExt;
            // Only a socket nobody serves is left over from an earlier run; anything else at
            // the path (a typo in --socket) is not ours to delete.
            if !meta.file_type().is_socket() {
                bail!("{} exists and is not a socket", path.display());
            }
            match UnixStream::connect(path) {
                Err(e) if e.kind() == std::io::ErrorKind::ConnectionRefused => std::fs::remove_file(path)?,
                Ok(_) => bail!("{} is served by another process", path.display()),
                Err(e) => return Err(e).with_context(|| format!("{} is in use", path.display())),
            }
        }
        let listener = UnixListener::bind(path).with_context(|| format!("binding {}", path.display()))?;
        let publisher = Self { shared: Arc::default(), path: path.to_owned() };
        let shared = publisher.shared.clone();
        thread::spawn(move || {
            for stream in listener.incoming().flatten() {
                let (tx, rx) = sync_channel::<String>(BACKLOG);
                let mut first = line("hello", json!({"version": "0.1.0", "source": "carobd"}));
                {
                    let mut s = shared.lock().unwrap();
                    for (_, l) in &s.latest {
                        first.push_str(l);
                    }
                    s.clients.push(tx);
                    s.listening += 1;
                }
                // Apps never write, so a read ends only when the app hangs up: that is how
                // carobd knows nobody is listening, even with no events going out.
                if let Ok(mut hangup) = stream.try_clone() {
                    let shared = shared.clone();
                    thread::spawn(move || {
                        let mut buf = [0u8; 64];
                        while matches!(hangup.read(&mut buf), Ok(n) if n > 0) {}
                        let mut s = shared.lock().unwrap();
                        s.listening -= 1;
                        s.last_left = Some(Instant::now());
                    });
                }
                thread::spawn(move || {
                    let mut stream = stream;
                    if stream.write_all(first.as_bytes()).is_err() {
                        return;
                    }
                    for l in rx {
                        if stream.write_all(l.as_bytes()).is_err() {
                            return;
                        }
                    }
                });
            }
        });
        Ok(publisher)
    }

    pub fn publish(&self, kind: &str, fields: Value) {
        let l = line(kind, fields);
        let mut s = self.shared.lock().unwrap();
        match s.latest.iter_mut().find(|(k, _)| k == kind) {
            Some(slot) => slot.1 = l.clone(),
            None => s.latest.push((kind.to_owned(), l.clone())),
        }
        s.clients.retain(|tx| match tx.try_send(l.clone()) {
            Ok(()) => true,
            Err(TrySendError::Full(_)) => false,
            Err(TrySendError::Disconnected(_)) => false,
        });
    }

    /// Whether an app is listening, or one left less than `grace` ago.
    pub fn wanted(&self, grace: Duration) -> bool {
        let s = self.shared.lock().unwrap();
        s.listening > 0 || s.last_left.is_some_and(|t| t.elapsed() < grace)
    }

    pub fn path(&self) -> &Path {
        &self.path
    }
}

impl Drop for Publisher {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.path);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::{BufRead, BufReader};

    #[test]
    fn hello_snapshot_and_live() {
        let dir = std::env::temp_dir().join(format!("carobd-test-{}", std::process::id()));
        let path = dir.join("obd.sock");
        let p = Publisher::start(&path).unwrap();
        p.publish("engine", json!({"rpm": 800.0}));
        let stream = UnixStream::connect(&path).unwrap();
        let mut lines = BufReader::new(stream).lines();
        let next = |l: Option<std::io::Result<String>>| serde_json::from_str::<Value>(&l.unwrap().unwrap()).unwrap();
        assert_eq!(next(lines.next())["event"], "hello");
        assert_eq!(next(lines.next())["rpm"], 800.0);
        // Give the server a moment to register the client before the live event.
        std::thread::sleep(std::time::Duration::from_millis(50));
        p.publish("engine", json!({"rpm": 2150.0}));
        assert_eq!(next(lines.next())["rpm"], 2150.0);
        drop(p);
        assert!(!path.exists());
        let _ = std::fs::remove_dir(&dir);
    }

    #[test]
    fn keeps_a_file_that_is_not_a_socket() {
        let dir = std::env::temp_dir().join(format!("carobd-test-file-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("notes.txt");
        std::fs::write(&path, "keep me").unwrap();
        assert!(Publisher::start(&path).is_err());
        assert_eq!(std::fs::read_to_string(&path).unwrap(), "keep me");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn replaces_a_stale_socket() {
        let dir = std::env::temp_dir().join(format!("carobd-test-stale-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("obd.sock");
        drop(std::os::unix::net::UnixListener::bind(&path).unwrap());
        assert!(path.exists());
        let p = Publisher::start(&path).unwrap();
        assert!(UnixStream::connect(&path).is_ok());
        drop(p);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn knows_when_an_app_is_listening() {
        let dir = std::env::temp_dir().join(format!("carobd-test-listening-{}", std::process::id()));
        let path = dir.join("obd.sock");
        let p = Publisher::start(&path).unwrap();
        let grace = Duration::from_secs(60);
        assert!(!p.wanted(grace));
        let app = UnixStream::connect(&path).unwrap();
        std::thread::sleep(Duration::from_millis(50));
        assert!(p.wanted(Duration::ZERO));
        drop(app);
        std::thread::sleep(Duration::from_millis(50));
        assert!(!p.wanted(Duration::ZERO));
        assert!(p.wanted(grace));
        drop(p);
        let _ = std::fs::remove_dir_all(&dir);
    }
}
