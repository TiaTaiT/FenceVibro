use crate::constants::MAX_BATCH_SAMPLES;
use crate::lis3dh::{DataRate, Sample, Scale};

/// Binary packet sync bytes (little-endian magic `0x55AA` / wire order `0xAA 0x55`).
pub const SYNC_0: u8 = 0xAA;
pub const SYNC_1: u8 = 0x55;

/// Header size: sync(2) + flags(1) + seq(2) + timestamp_ms(4) + count(1) = 10 bytes.
pub const HEADER_LEN: usize = 10;
/// Trailer size: CRC-16-CCITT (2 bytes).
pub const CRC_LEN: usize = 2;
/// Maximum encoded packet length in bytes.
pub const MAX_PACKET_LEN: usize = HEADER_LEN + (MAX_BATCH_SAMPLES * 6) + CRC_LEN;

/// Packet flags bit layout:
/// - bits [2:0]: ODR code (`DataRate::code()`)
/// - bits [4:3]: Full-scale code (`Scale::code()`)
/// - bit  [5]:   LIS3DH FIFO overrun flag
/// - bits [7:6]: Protocol version (`0b00` = v0 / raw 12-bit signed i16 XYZ)
#[inline]
pub const fn pack_flags(odr: DataRate, scale: Scale, fifo_overrun: bool) -> u8 {
    (odr.code() & 0x07) | ((scale.code() & 0x03) << 3) | ((fifo_overrun as u8) << 5)
}

/// Encodes a batch of accelerometer samples into `out` and returns the total frame length.
///
/// Wire format (all multi-byte integers are little-endian):
/// ```text
/// Offset  Size    Field
/// 0       2       Sync: 0xAA, 0x55
/// 2       1       Flags: [7:6]=ver(0), [5]=overrun, [4:3]=scale_code, [2:0]=odr_code
/// 3       2       seq: u16 (wrapping packet counter)
/// 5       4       timestamp_ms: u32 (MCU monotonic ms when batch was read)
/// 9       1       count: u8 (number of XYZ samples)
/// 10      6*N     samples: N * (x: i16, y: i16, z: i16)
/// 10+6*N  2       crc16: u16 (CRC-16/CCITT-FALSE over bytes [2 .. 10+6*N])
/// ```
pub fn encode_batch(
    out: &mut [u8; MAX_PACKET_LEN],
    odr: DataRate,
    scale: Scale,
    fifo_overrun: bool,
    seq: u16,
    timestamp_ms: u32,
    samples: &[Sample],
) -> usize {
    let count = samples.len().min(MAX_BATCH_SAMPLES);

    out[0] = SYNC_0;
    out[1] = SYNC_1;
    out[2] = pack_flags(odr, scale, fifo_overrun);

    let seq_bytes = seq.to_le_bytes();
    out[3] = seq_bytes[0];
    out[4] = seq_bytes[1];

    let ts_bytes = timestamp_ms.to_le_bytes();
    out[5] = ts_bytes[0];
    out[6] = ts_bytes[1];
    out[7] = ts_bytes[2];
    out[8] = ts_bytes[3];

    out[9] = count as u8;

    let mut pos = HEADER_LEN;
    for s in &samples[..count] {
        let xb = s.x.to_le_bytes();
        let yb = s.y.to_le_bytes();
        let zb = s.z.to_le_bytes();
        out[pos] = xb[0];
        out[pos + 1] = xb[1];
        out[pos + 2] = yb[0];
        out[pos + 3] = yb[1];
        out[pos + 4] = zb[0];
        out[pos + 5] = zb[1];
        pos += 6;
    }

    let crc = crc16_ccitt(&out[2..pos]);
    let crc_bytes = crc.to_le_bytes();
    out[pos] = crc_bytes[0];
    out[pos + 1] = crc_bytes[1];
    pos + CRC_LEN
}

/// CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflection, no final XOR).
pub fn crc16_ccitt(data: &[u8]) -> u16 {
    let mut crc: u16 = 0xFFFF;
    for &byte in data {
        crc ^= (byte as u16) << 8;
        for _ in 0..8 {
            if (crc & 0x8000) != 0 {
                crc = (crc << 1) ^ 0x1021;
            } else {
                crc <<= 1;
            }
        }
    }
    crc
}
