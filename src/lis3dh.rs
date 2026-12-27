use embedded_hal::blocking::spi::Transfer;
use embedded_hal::digital::v2::OutputPin;

/// Expected LIS3DH `WHO_AM_I` register value.
pub const WHO_AM_I_EXPECTED: u8 = 0x33;

/// SPI command flags (datasheet Table 21).
const SPI_READ: u8 = 0x80;
const SPI_MULTI: u8 = 0x40;

/// LIS3DH register addresses (datasheet Table 20).
#[allow(dead_code)]
mod reg {
    pub const WHO_AM_I: u8 = 0x0F;
    pub const CTRL_REG1: u8 = 0x20;
    pub const CTRL_REG2: u8 = 0x21;
    pub const CTRL_REG3: u8 = 0x22;
    pub const CTRL_REG4: u8 = 0x23;
    pub const CTRL_REG5: u8 = 0x24;
    pub const CTRL_REG6: u8 = 0x25;
    pub const STATUS_REG: u8 = 0x27;
    pub const OUT_X_L: u8 = 0x28;
    pub const FIFO_CTRL_REG: u8 = 0x2E;
    pub const FIFO_SRC_REG: u8 = 0x2F;
}

/// Output Data Rate (CTRL_REG1 bits [7:4]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum DataRate {
    PowerDown = 0x0,
    Hz1 = 0x1,
    Hz10 = 0x2,
    Hz25 = 0x3,
    Hz50 = 0x4,
    Hz100 = 0x5,
    Hz200 = 0x6,
    Hz400 = 0x7,
    /// 1.344 kHz in High-Resolution / Normal mode.
    Hz1344 = 0x9,
}

impl DataRate {
    /// Returns the ODR in Hz for logging and protocol metadata.
    pub const fn hz(self) -> u16 {
        match self {
            DataRate::PowerDown => 0,
            DataRate::Hz1 => 1,
            DataRate::Hz10 => 10,
            DataRate::Hz25 => 25,
            DataRate::Hz50 => 50,
            DataRate::Hz100 => 100,
            DataRate::Hz200 => 200,
            DataRate::Hz400 => 400,
            DataRate::Hz1344 => 1344,
        }
    }

    /// 3-bit code used in protocol packet flags.
    pub const fn code(self) -> u8 {
        match self {
            DataRate::Hz1 => 0,
            DataRate::Hz10 => 1,
            DataRate::Hz25 => 2,
            DataRate::Hz50 => 3,
            DataRate::Hz100 => 4,
            DataRate::Hz200 => 5,
            DataRate::Hz400 => 6,
            DataRate::Hz1344 => 7,
            DataRate::PowerDown => 0,
        }
    }
}

/// Full-scale selection (CTRL_REG4 bits [5:4]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Scale {
    G2 = 0x0,
    G4 = 0x1,
    G8 = 0x2,
    G16 = 0x3,
}

impl Scale {
    /// Returns the full-scale range in g.
    pub const fn g(self) -> u8 {
        match self {
            Scale::G2 => 2,
            Scale::G4 => 4,
            Scale::G8 => 8,
            Scale::G16 => 16,
        }
    }

    /// 2-bit code used in protocol packet flags.
    pub const fn code(self) -> u8 {
        self as u8
    }
}

/// Single 3-axis sample (signed 12-bit High-Resolution value, right-aligned in `i16`: -2048..=2047).
/// Conversion to g:
/// - ±2g:  1 mg / LSB
/// - ±4g:  2 mg / LSB
/// - ±8g:  4 mg / LSB
/// - ±16g: 12 mg / LSB
#[derive(Clone, Copy, Debug, Default)]
pub struct Sample {
    pub x: i16,
    pub y: i16,
    pub z: i16,
}

/// Driver errors.
#[derive(Debug)]
pub enum Error<SpiE, PinE> {
    Spi(SpiE),
    Pin(PinE),
    InvalidWhoAmI(u8),
}

/// Lightweight LIS3DH 4-wire SPI driver supporting FIFO Stream mode and INT1 watermark.
pub struct Lis3dh<SPI, CS> {
    spi: SPI,
    cs: CS,
}

impl<SPI, CS, SpiE, PinE> Lis3dh<SPI, CS>
where
    SPI: Transfer<u8, Error = SpiE>,
    CS: OutputPin<Error = PinE>,
{
    /// Creates the driver instance and verifies `WHO_AM_I == 0x33`.
    pub fn new(spi: SPI, mut cs: CS) -> Result<Self, Error<SpiE, PinE>> {
        cs.set_high().map_err(Error::Pin)?;
        let mut dev = Self { spi, cs };
        let id = dev.who_am_i()?;
        if id != WHO_AM_I_EXPECTED {
            return Err(Error::InvalidWhoAmI(id));
        }
        Ok(dev)
    }

    /// Reads the `WHO_AM_I` register (0x0F).
    pub fn who_am_i(&mut self) -> Result<u8, Error<SpiE, PinE>> {
        self.read_reg(reg::WHO_AM_I)
    }

    /// Configures LIS3DH for High-Resolution 12-bit continuous vibration capture using
    /// hardware FIFO in Stream mode with `INT1` watermark interrupt.
    pub fn configure_fifo_stream(
        &mut self,
        odr: DataRate,
        scale: Scale,
        watermark: u8,
    ) -> Result<(), Error<SpiE, PinE>> {
        let wtm = watermark.clamp(1, 31);

        // Power down and reset FIFO to Bypass before reconfiguring.
        self.write_reg(reg::CTRL_REG1, 0x00)?;
        self.write_reg(reg::CTRL_REG5, 0x00)?;
        self.write_reg(reg::FIFO_CTRL_REG, 0x00)?;

        // CTRL_REG2: High-pass filter disabled so raw gravity + vibration are preserved for analysis.
        self.write_reg(reg::CTRL_REG2, 0x00)?;

        // CTRL_REG3: Route FIFO watermark interrupt (I1_WTM = bit 2) to INT1 pin.
        self.write_reg(reg::CTRL_REG3, 0x04)?;

        // CTRL_REG4: BDU=1 (bit 7), BLE=0 (little-endian), FS=[5:4], HR=1 (bit 3, 12-bit mode).
        let ctrl4 = 0x80 | ((scale as u8) << 4) | 0x08;
        self.write_reg(reg::CTRL_REG4, ctrl4)?;

        // CTRL_REG5: FIFO_EN=1 (bit 6).
        self.write_reg(reg::CTRL_REG5, 0x40)?;

        // CTRL_REG6: Active-high interrupts (INT_POLARITY = 0).
        self.write_reg(reg::CTRL_REG6, 0x00)?;

        // FIFO_CTRL_REG: Stream mode (FM = 0b10 -> 0x80) | watermark threshold [4:0].
        self.write_reg(reg::FIFO_CTRL_REG, 0x80 | (wtm & 0x1F))?;

        // CTRL_REG1: ODR=[7:4], LPen=0 (High-Res requires LPen=0 & HR=1), Zen=1, Yen=1, Xen=1.
        let ctrl1 = ((odr as u8) << 4) | 0x07;
        self.write_reg(reg::CTRL_REG1, ctrl1)?;

        Ok(())
    }

    /// Reads `FIFO_SRC_REG` and drains all available samples into `out`.
    /// Returns `(samples_read, overrun_occurred)`.
    pub fn drain_fifo(&mut self, out: &mut [Sample]) -> Result<(usize, bool), Error<SpiE, PinE>> {
        let fifo_src = self.read_reg(reg::FIFO_SRC_REG)?;
        let overrun = (fifo_src & 0x40) != 0;
        let empty = (fifo_src & 0x20) != 0;
        let mut count = (fifo_src & 0x1F) as usize;

        // Per LIS3DH datasheet: when OVRN_FIFO is set, 32 samples are stored even though FSS=31.
        if overrun {
            count = 32;
        } else if empty && count == 0 {
            return Ok((0, false));
        }

        let to_read = count.min(out.len());
        for slot in out.iter_mut().take(to_read) {
            *slot = self.read_sample_raw()?;
        }

        Ok((to_read, overrun))
    }

    /// Reads one 6-byte XYZ sample (OUT_X_L..OUT_Z_H) via SPI auto-increment.
    fn read_sample_raw(&mut self) -> Result<Sample, Error<SpiE, PinE>> {
        let mut buf = [reg::OUT_X_L | SPI_READ | SPI_MULTI, 0, 0, 0, 0, 0, 0];
        self.transfer(&mut buf)?;

        // In 12-bit High-Resolution mode, data is left-justified in 16-bit two's complement.
        // Arithmetic shift right by 4 produces signed 12-bit counts (-2048..=2047).
        let x = i16::from_le_bytes([buf[1], buf[2]]) >> 4;
        let y = i16::from_le_bytes([buf[3], buf[4]]) >> 4;
        let z = i16::from_le_bytes([buf[5], buf[6]]) >> 4;

        Ok(Sample { x, y, z })
    }

    fn read_reg(&mut self, addr: u8) -> Result<u8, Error<SpiE, PinE>> {
        let mut buf = [addr | SPI_READ, 0x00];
        self.transfer(&mut buf)?;
        Ok(buf[1])
    }

    fn write_reg(&mut self, addr: u8, val: u8) -> Result<(), Error<SpiE, PinE>> {
        let mut buf = [addr & 0x3F, val];
        self.transfer(&mut buf)?;
        Ok(())
    }

    fn transfer(&mut self, buf: &mut [u8]) -> Result<(), Error<SpiE, PinE>> {
        self.cs.set_low().map_err(Error::Pin)?;
        let res = self.spi.transfer(buf);
        let cs_res = self.cs.set_high();
        res.map_err(Error::Spi)?;
        cs_res.map_err(Error::Pin)?;
        Ok(())
    }
}
