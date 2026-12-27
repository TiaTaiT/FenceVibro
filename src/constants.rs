use crate::lis3dh::{DataRate, Scale};

/// System clock frequency (HSI16 = 16 MHz, 0 flash wait states in default Vcore Range 2).
pub const SYSCLK_HZ: u32 = 16_000_000;

/// SysTick monotonic tick rate in Hz (1 ms resolution).
pub const MONO_TICK_HZ: u32 = 1_000;

/// LIS3DH SPI1 clock frequency in Hz (1 MHz is clean with default GPIO slew rate; 16-sample FIFO drain takes <1 ms).
pub const LIS3DH_SPI_HZ: u32 = 1_000_000;

/// UART1 baud rate (conservative for >=250 m RS-485 twisted pair cable).
/// At 38,400 bps (8N1 = 3,840 B/s), 400 Hz binary frames use ~70% bus capacity (11.9 ms idle gap);
/// 200 Hz binary frames use ~35% bus capacity (51.9 ms idle gap).
pub const UART1_BAUD: u32 = 38_400;

/// LIS3DH output data rate. Change to `DataRate::Hz200` for lower RS-485 bus utilization.
pub const SENSOR_ODR: DataRate = DataRate::Hz400;

/// LIS3DH full-scale measurement range (±4g = 2 mg/LSB in 12-bit High-Resolution mode).
pub const SENSOR_SCALE: Scale = Scale::G4;

/// Number of samples buffered in LIS3DH hardware FIFO before INT1 watermark triggers.
/// Must be in 1..=31. 16 samples @ 400 Hz = 25 packets/s (40 ms period).
pub const FIFO_WATERMARK: u8 = 16;

/// Maximum samples drained per interrupt / packet (matches LIS3DH 32-level FIFO).
pub const MAX_BATCH_SAMPLES: usize = 32;

/// Ring buffer capacity (bytes) for UART1 TX interrupt queue.
/// Holds >2 full 16-sample packets (108 B each).
pub const UART_TX_QUEUE_CAP: usize = 256;

/// Ring buffer capacity (bytes) for USB CDC-ACM TX queue.
pub const USB_TX_QUEUE_CAP: usize = 256;

/// RTT up-channel buffer size in bytes (kept compact for 8 KB SRAM).
pub const RTT_BUFFER_SIZE: usize = 256;

/// USB device descriptors (pid.codes test VID/PID; replace with production IDs later).
pub const USB_VID: u16 = 0x16c0;
pub const USB_PID: u16 = 0x27dd;
pub const USB_MANUFACTURER: &str = "DPLS";
pub const USB_PRODUCT: &str = "Vibron LIS3DH Sensor";
pub const USB_SERIAL_NUMBER: &str = "VIBRON-0001";
