//! A serial port in raw mode with read timeouts: a USB adapter (/dev/ttyUSB0, /dev/ttyACM0) or
//! a Bluetooth one bound to /dev/rfcomm0.

use std::fs::{File, OpenOptions};
use std::io::{self, Read, Write};
use std::os::fd::AsRawFd;
use std::os::unix::fs::OpenOptionsExt;
use std::path::Path;

/// The speeds `open` sets.
pub const BAUDS: [u32; 4] = [9600, 38400, 115200, 230400];

pub struct Serial {
    file: File,
}

impl Serial {
    pub fn open(path: &Path, baud: u32) -> io::Result<Self> {
        let file = OpenOptions::new()
            .read(true)
            .write(true)
            .custom_flags(libc::O_NOCTTY)
            .open(path)?;
        let speed = match baud {
            9600 => libc::B9600,
            38400 => libc::B38400,
            115200 => libc::B115200,
            230400 => libc::B230400,
            _ => return Err(io::Error::new(io::ErrorKind::InvalidInput, "baud: 9600, 38400, 115200 or 230400")),
        };
        // SAFETY: tcgetattr and tcsetattr on a descriptor we own, into a zeroed termios.
        unsafe {
            let mut tio: libc::termios = std::mem::zeroed();
            if libc::tcgetattr(file.as_raw_fd(), &mut tio) != 0 {
                return Err(io::Error::last_os_error());
            }
            libc::cfmakeraw(&mut tio);
            libc::cfsetispeed(&mut tio, speed);
            libc::cfsetospeed(&mut tio, speed);
            tio.c_cflag |= libc::CLOCAL | libc::CREAD;
            // Reads return after 0.5 s without data, so a silent adapter cannot hang.
            tio.c_cc[libc::VMIN] = 0;
            tio.c_cc[libc::VTIME] = 5;
            if libc::tcsetattr(file.as_raw_fd(), libc::TCSANOW, &tio) != 0 {
                return Err(io::Error::last_os_error());
            }
        }
        Ok(Self { file })
    }
}

impl Read for Serial {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        match self.file.read(buf)? {
            // VTIME ran out: no data yet, not the end of the stream.
            0 => Err(io::ErrorKind::WouldBlock.into()),
            n => Ok(n),
        }
    }
}

impl Write for Serial {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        self.file.write(buf)
    }
    fn flush(&mut self) -> io::Result<()> {
        self.file.flush()
    }
}
