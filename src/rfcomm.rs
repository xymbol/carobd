//! A Bluetooth Classic serial link (RFCOMM) straight to a paired adapter such as the OBDLink
//! MX+, by address, without root or /dev/rfcomm. Pair it once with bluetoothctl first.

use std::io::{self, Read, Write};
use std::os::fd::{AsRawFd, FromRawFd, OwnedFd};
use std::time::Duration;

const BTPROTO_RFCOMM: libc::c_int = 3;

/// struct sockaddr_rc from <bluetooth/rfcomm.h>; the address is stored least significant byte
/// first, the reverse of how it is written.
#[repr(C)]
struct SockaddrRc {
    family: libc::sa_family_t,
    bdaddr: [u8; 6],
    channel: u8,
}

pub struct Rfcomm {
    fd: OwnedFd,
}

/// "00:04:3E:AB:CD:EF" as stored in sockaddr_rc.
pub fn parse_address(text: &str) -> io::Result<[u8; 6]> {
    let parts: Vec<u8> = text
        .split(':')
        .map(|p| u8::from_str_radix(p, 16))
        .collect::<Result<_, _>>()
        .map_err(|_| io::Error::new(io::ErrorKind::InvalidInput, "address like 00:04:3E:AB:CD:EF"))?;
    let bytes: [u8; 6] = parts
        .try_into()
        .map_err(|_| io::Error::new(io::ErrorKind::InvalidInput, "address like 00:04:3E:AB:CD:EF"))?;
    let mut reversed = bytes;
    reversed.reverse();
    Ok(reversed)
}

impl Rfcomm {
    pub fn connect(address: &str, channel: u8) -> io::Result<Self> {
        let bdaddr = parse_address(address)?;
        // SAFETY: a plain socket, connect and setsockopt on a descriptor we own, with correctly
        // sized structures.
        unsafe {
            let raw = libc::socket(libc::AF_BLUETOOTH, libc::SOCK_STREAM, BTPROTO_RFCOMM);
            if raw < 0 {
                return Err(io::Error::last_os_error());
            }
            let fd = OwnedFd::from_raw_fd(raw);
            let addr = SockaddrRc { family: libc::AF_BLUETOOTH as libc::sa_family_t, bdaddr, channel };
            if libc::connect(
                fd.as_raw_fd(),
                (&addr as *const SockaddrRc).cast(),
                std::mem::size_of::<SockaddrRc>() as libc::socklen_t,
            ) != 0
            {
                return Err(io::Error::last_os_error());
            }
            // Reads give up after half a second, so a silent adapter cannot hang the reader.
            let timeout = libc::timeval { tv_sec: 0, tv_usec: Duration::from_millis(500).as_micros() as _ };
            libc::setsockopt(
                fd.as_raw_fd(),
                libc::SOL_SOCKET,
                libc::SO_RCVTIMEO,
                (&timeout as *const libc::timeval).cast(),
                std::mem::size_of::<libc::timeval>() as libc::socklen_t,
            );
            Ok(Self { fd })
        }
    }
}

impl Read for Rfcomm {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        // SAFETY: reading into a buffer we own.
        let n = unsafe { libc::read(self.fd.as_raw_fd(), buf.as_mut_ptr().cast(), buf.len()) };
        if n < 0 { Err(io::Error::last_os_error()) } else { Ok(n as usize) }
    }
}

impl Write for Rfcomm {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        // SAFETY: writing from a buffer we own.
        let n = unsafe { libc::write(self.fd.as_raw_fd(), buf.as_ptr().cast(), buf.len()) };
        if n < 0 { Err(io::Error::last_os_error()) } else { Ok(n as usize) }
    }
    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn addresses_are_stored_backwards() {
        assert_eq!(parse_address("00:04:3E:AB:CD:EF").unwrap(), [0xEF, 0xCD, 0xAB, 0x3E, 0x04, 0x00]);
        assert!(parse_address("00:04:3E").is_err());
        assert!(parse_address("zz:04:3E:AB:CD:EF").is_err());
    }
}
