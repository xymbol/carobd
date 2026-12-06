//! carobd's options, from the command line or from `~/.config/carobd/config`, which holds the
//! same options as the command line: whitespace separated, `#` to the end of a line is a
//! comment. The file is what the user service runs with.

use std::path::{Path, PathBuf};

use anyhow::{Context, Result, bail};

/// Exit status for a missing or wrong config (sysexits' EX_CONFIG): the user service does
/// not restart on it, since only an edit fixes it.
pub const EX_CONFIG: i32 = 78;

pub enum Link {
    Bluetooth(String, u8),
    Serial(PathBuf, u32),
    Tcp(String),
}

#[derive(Default)]
pub struct Options {
    pub link: Option<Link>,
    pub socket: Option<PathBuf>,
    pub once: bool,
    pub help: bool,
}

impl Options {
    pub fn parse(args: impl IntoIterator<Item = String>) -> Result<Self> {
        let mut args = args.into_iter();
        let (mut links, mut channel, mut baud) = (Vec::new(), None, None);
        let mut options = Options::default();
        while let Some(arg) = args.next() {
            match arg.as_str() {
                "--bt" => links.push(Link::Bluetooth(args.next().context("--bt ADDRESS")?, 0)),
                "--channel" => channel = Some(args.next().context("--channel N")?),
                "--serial" => links.push(Link::Serial(args.next().context("--serial PATH")?.into(), 0)),
                "--baud" => baud = Some(args.next().context("--baud N")?),
                "--tcp" => links.push(Link::Tcp(args.next().context("--tcp HOST:PORT")?)),
                "--socket" => options.socket = Some(args.next().context("--socket PATH")?.into()),
                "--once" => options.once = true,
                "-h" | "--help" => {
                    options.help = true;
                    return Ok(options);
                }
                _ => bail!("unknown argument {arg}"),
            }
        }
        if links.len() > 1 {
            bail!("more than one adapter: use one of --bt, --serial or --tcp");
        }
        // --channel and --baud go with their own adapter, so neither is ever silently ignored.
        let link = links.pop();
        if channel.is_some() && !matches!(link, Some(Link::Bluetooth(..))) {
            bail!("--channel goes with --bt");
        }
        if baud.is_some() && !matches!(link, Some(Link::Serial(..))) {
            bail!("--baud goes with --serial");
        }
        options.link = match link {
            Some(Link::Bluetooth(address, _)) => {
                crate::rfcomm::parse_address(&address)
                    .map_err(|_| anyhow::anyhow!("{address:?} is not a Bluetooth address, such as 00:04:3E:AB:CD:EF"))?;
                let channel = match channel {
                    None => 1,
                    Some(c) => c.parse().ok().filter(|c| (1..=30).contains(c)).with_context(|| format!("--channel {c}: use 1 to 30"))?,
                };
                Some(Link::Bluetooth(address, channel))
            }
            Some(Link::Serial(path, _)) => {
                let baud = match baud {
                    None => 115200,
                    Some(b) => b
                        .parse()
                        .ok()
                        .filter(|b| crate::serial::BAUDS.contains(b))
                        .with_context(|| format!("--baud {b}: use 9600, 38400, 115200 or 230400"))?,
                };
                Some(Link::Serial(path, baud))
            }
            Some(Link::Tcp(address)) => {
                let port = address.rsplit_once(':').filter(|(host, _)| !host.is_empty()).map(|(_, port)| port.parse::<u16>());
                if !matches!(port, Some(Ok(p)) if p > 0) {
                    bail!("{address:?} is not HOST:PORT, such as 192.168.0.10:35000");
                }
                Some(Link::Tcp(address))
            }
            None => None,
        };
        Ok(options)
    }

    /// The file's options under the command line's: the command line's socket wins, and
    /// --once or --help come only from the command line.
    pub fn merge(self, cli: Options) -> Options {
        Options { link: self.link, socket: cli.socket.or(self.socket), once: cli.once, help: cli.help }
    }
}

pub fn path() -> PathBuf {
    std::env::var_os("XDG_CONFIG_HOME")
        .filter(|d| !d.is_empty())
        .map(PathBuf::from)
        .or_else(|| std::env::var_os("HOME").map(|h| PathBuf::from(h).join(".config")))
        .unwrap_or_default()
        .join("carobd")
        .join("config")
}

/// What to put in the file, for the error message.
pub fn example(path: &Path) -> String {
    format!(
        "Name the adapter on the command line (carobd --help), or in {}, for example:\n\n    --bt 00:04:3E:AB:CD:EF",
        path.display()
    )
}

/// The file's options: an adapter, and optionally --channel, --baud and --socket.
pub fn read(path: &Path) -> Result<Options> {
    let text = match std::fs::read_to_string(path) {
        Ok(text) => text,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => bail!("no adapter given and no {}", path.display()),
        Err(e) => return Err(e).with_context(|| format!("reading {}", path.display())),
    };
    from_text(&text).with_context(|| format!("in {}", path.display()))
}

fn from_text(text: &str) -> Result<Options> {
    let words = text
        .lines()
        .flat_map(|line| line.split('#').next().unwrap_or_default().split_whitespace())
        .map(str::to_owned);
    let options = Options::parse(words)?;
    // Either would make the service exit at once, successfully, and stay down.
    if options.once || options.help {
        bail!("--once and --help belong on the command line, not in the config");
    }
    if options.link.is_none() {
        bail!("no adapter: add --bt, --serial or --tcp");
    }
    Ok(options)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn args(line: &str) -> Options {
        Options::parse(line.split_whitespace().map(str::to_owned)).unwrap()
    }

    #[test]
    fn reads_the_adapter_and_skips_comments() {
        let options = from_text("# The car's OBDLink MX+\n--bt 00:04:3E:8C:FF:F4  # under the dash\n").unwrap();
        assert!(matches!(options.link, Some(Link::Bluetooth(ref a, 1)) if a == "00:04:3E:8C:FF:F4"));
        let options = from_text("--serial /dev/ttyUSB0\n--baud 38400\n--socket /tmp/obd.sock").unwrap();
        assert!(matches!(options.link, Some(Link::Serial(_, 38400))));
        assert_eq!(options.socket, Some(PathBuf::from("/tmp/obd.sock")));
    }

    #[test]
    fn refuses_what_would_stop_the_service() {
        for text in ["", "# nothing yet", "--socket /tmp/obd.sock", "--bt 00:04:3E:8C:FF:F4 --once",
                     "--bt 00:04:3E:8C:FF:F4 --help", "--bt 00:04:3E:8C:FF:F4 --tcp 127.0.0.1:35000",
                     "--bt 00:04:3E", "--serial /dev/ttyUSB0 --baud 57600", "--bt",
                     "--bt 00:04:3E:8C:FF:F4 --channel 31", "--bt 00:04:3E:8C:FF:F4 --baud 38400",
                     "--serial /dev/ttyUSB0 --channel 2", "--tcp 127.0.0.1", "--tcp :35000",
                     "--tcp localhost:obd"] {
            assert!(from_text(text).is_err(), "{text:?} should be refused");
        }
    }

    #[test]
    fn help_wins_on_the_command_line() {
        assert!(args("--help --bt").help);
        assert!(matches!(args("--tcp localhost:35000").link, Some(Link::Tcp(_))));
        assert!(Options::parse(["--baud".to_owned(), "38400".to_owned()]).is_err());
    }

    #[test]
    fn the_command_line_goes_on_top() {
        let file = from_text("--bt 00:04:3E:8C:FF:F4 --socket /tmp/file.sock").unwrap();
        let options = file.merge(args("--once --socket /tmp/cli.sock"));
        assert!(options.once);
        assert!(matches!(options.link, Some(Link::Bluetooth(..))));
        assert_eq!(options.socket, Some(PathBuf::from("/tmp/cli.sock")));
        let options = from_text("--bt 00:04:3E:8C:FF:F4 --socket /tmp/file.sock").unwrap().merge(args(""));
        assert_eq!(options.socket, Some(PathBuf::from("/tmp/file.sock")));
    }
}
