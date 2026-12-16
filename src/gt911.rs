//! GT911 capacitive touch controller: the first touch point, the touch key and the frame
//! handshake.
//!
//! Ported from `TouchBackend.cpp` of the C++ firmware.

use embedded_hal::i2c::I2c;

/// The two I2C addresses of the GT911: the one it takes with its interrupt line low during
/// reset, and the one with the line high.
pub const ADDRESSES: [u8; 2] = [0x5D, 0x14];

/// Product identifier: four ASCII characters, "911" and a zero for GT911.
const PRODUCT_ID: u16 = 0x8140;
/// Status: bit 7 a new frame is ready, bit 4 the touch key, bits 3:0 the number of contacts.
/// Writing zero hands the frame back to the controller.
const STATUS: u16 = 0x814E;
/// The first point record: X low, X high, Y low, Y high, then its size and a reserved byte.
const POINT: u16 = 0x8150;

/// What one poll of the controller found.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Touch {
    /// The controller had a new frame. Without one, `contacts` and `home` repeat the last frame.
    pub fresh: bool,
    /// Number of fingers on the panel.
    pub contacts: u8,
    /// Coordinates of the first contact, in the controller's own axes; set only for a new frame
    /// with exactly one contact.
    pub x: u16,
    pub y: u16,
    /// The touch key below the screen is down.
    pub home: bool,
}

/// Decodes a status byte and the first four bytes of the first point record.
pub fn decode(status: u8, point: [u8; 4]) -> Touch {
    let mut touch = Touch::default();
    if status & 0x80 == 0 {
        return touch;
    }
    touch.fresh = true;
    touch.home = status & 0x10 != 0;
    touch.contacts = status & 0x0F;
    if touch.contacts == 1 {
        let [x_low, x_high, y_low, y_high] = point;
        touch.x = u16::from_le_bytes([x_low, x_high]);
        touch.y = u16::from_le_bytes([y_low, y_high]);
    }
    touch
}

/// GT911 at one of its [`ADDRESSES`]. Powering it up and resetting it, which selects the
/// address, is up to the board.
pub struct Gt911<I2C> {
    i2c: I2C,
    address: u8,
    contacts: u8,
    home: bool,
}

impl<I2C: I2c> Gt911<I2C> {
    pub fn new(i2c: I2C, address: u8) -> Self {
        Self { i2c, address, contacts: 0, home: false }
    }

    /// The bus back.
    pub fn release(self) -> I2C {
        self.i2c
    }

    /// The product identifier, four ASCII bytes ("911\0" for a GT911). Answers only at the
    /// address the controller took, so it also finds the controller.
    pub fn product_id(&mut self) -> Result<[u8; 4], I2C::Error> {
        let mut id = [0u8; 4];
        self.read(PRODUCT_ID, &mut id)?;
        Ok(id)
    }

    /// Reads the controller once. A frame is acknowledged only after it was read completely,
    /// so a failed poll leaves it for the next one.
    pub fn poll(&mut self) -> Result<Touch, I2C::Error> {
        let mut status = [0u8];
        self.read(STATUS, &mut status)?;
        let status = status[0];
        let mut point = [0u8; 8];
        if status & 0x80 != 0 && status & 0x0F == 1 {
            self.read(POINT, &mut point)?;
        }
        let [x_low, x_high, y_low, y_high, ..] = point;
        let mut touch = decode(status, [x_low, x_high, y_low, y_high]);
        if touch.fresh {
            // The register number and the zero go in one write.
            let [high, low] = STATUS.to_be_bytes();
            self.i2c.write(self.address, &[high, low, 0])?;
            self.contacts = touch.contacts;
            self.home = touch.home;
        } else {
            touch.contacts = self.contacts;
            touch.home = self.home;
        }
        Ok(touch)
    }

    /// Reads `data.len()` bytes from a register on: the 16-bit register number big-endian, then
    /// a repeated start.
    fn read(&mut self, register: u16, data: &mut [u8]) -> Result<(), I2C::Error> {
        self.i2c.write_read(self.address, &register.to_be_bytes(), data)
    }
}

#[cfg(test)]
mod tests {
    use embedded_hal::i2c::ErrorKind;
    use embedded_hal_mock::eh1::i2c::{Mock, Transaction};

    use super::*;

    const ADDRESS: u8 = 0x5D;

    fn status(value: u8) -> Transaction {
        Transaction::write_read(ADDRESS, vec![0x81, 0x4E], vec![value])
    }

    fn point(x: u16, y: u16) -> Transaction {
        let ([x_low, x_high], [y_low, y_high]) = (x.to_le_bytes(), y.to_le_bytes());
        Transaction::write_read(ADDRESS, vec![0x81, 0x50], vec![x_low, x_high, y_low, y_high, 0, 0, 0, 0])
    }

    fn acknowledge() -> Transaction {
        Transaction::write(ADDRESS, vec![0x81, 0x4E, 0x00])
    }

    #[test]
    fn frames_decode() {
        let point = [0xE0, 0x01, 0x20, 0x03];
        let touch = decode(0x81, point);
        assert!(touch.fresh && touch.contacts == 1 && !touch.home);
        assert_eq!((touch.x, touch.y), (480, 800));
        // No ready bit: nothing new.
        let stale = decode(0x01, point);
        assert_eq!(stale, Touch::default());
        // Ready with no contact, with the key, with two fingers: no coordinates.
        assert_eq!(decode(0x80, point).contacts, 0);
        assert!(decode(0x90, point).home);
        let two = decode(0x82, point);
        assert_eq!((two.contacts, two.x, two.y), (2, 0, 0));
    }

    #[test]
    fn product_id_reads_four_bytes() {
        let expectations = [Transaction::write_read(ADDRESS, vec![0x81, 0x40], b"911\0".to_vec())];
        let mut driver = Gt911::new(Mock::new(&expectations), ADDRESS);
        assert_eq!(driver.product_id(), Ok(*b"911\0"));
        driver.release().done();

        let absent = [Transaction::write_read(0x14, vec![0x81, 0x40], vec![0; 4]).with_error(ErrorKind::Other)];
        let mut driver = Gt911::new(Mock::new(&absent), 0x14);
        assert_eq!(driver.product_id(), Err(ErrorKind::Other));
        driver.release().done();
    }

    #[test]
    fn polls_and_acknowledges_frames() {
        let expectations = [
            // Nothing new: no point read, no acknowledgement.
            status(0x00),
            // One contact: the point, then the acknowledgement.
            status(0x81),
            point(480, 800),
            acknowledge(),
            // The frame was acknowledged: nothing new, the contact is held.
            status(0x01),
            // A key press with no contact: no point read.
            status(0x90),
            acknowledge(),
        ];
        let mut driver = Gt911::new(Mock::new(&expectations), ADDRESS);
        assert_eq!(driver.poll(), Ok(Touch::default()));
        assert_eq!(driver.poll(), Ok(Touch { fresh: true, contacts: 1, x: 480, y: 800, home: false }));
        let again = driver.poll().unwrap();
        assert!(!again.fresh, "an acknowledged frame is not delivered twice");
        assert_eq!(again.contacts, 1, "no new frame keeps the held contact");
        assert_eq!(driver.poll(), Ok(Touch { fresh: true, contacts: 0, home: true, ..Touch::default() }));
        driver.release().done();
    }

    #[test]
    fn a_failed_poll_leaves_the_frame_for_a_retry() {
        let expectations = [
            // A failed read of the point: no acknowledgement.
            status(0x81),
            point(480, 800).with_error(ErrorKind::Other),
            // A failed acknowledgement keeps the last frame's contacts.
            status(0x81),
            point(480, 800),
            acknowledge().with_error(ErrorKind::Other),
            status(0x00),
            // The retry delivers the frame.
            status(0x81),
            point(480, 800),
            acknowledge(),
            // A controller that does not answer.
            status(0x00).with_error(ErrorKind::Other),
        ];
        let mut driver = Gt911::new(Mock::new(&expectations), ADDRESS);
        assert_eq!(driver.poll(), Err(ErrorKind::Other));
        assert_eq!(driver.poll(), Err(ErrorKind::Other));
        assert_eq!(driver.poll().map(|touch| touch.contacts), Ok(0), "the frame never counted");
        assert!(driver.poll().unwrap().fresh);
        assert_eq!(driver.poll(), Err(ErrorKind::Other));
        driver.release().done();
    }
}
