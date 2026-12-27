use cortex_m::peripheral::Peripherals as CortexPeripherals;
use stm32l0xx_hal::{
    exti::{Exti, ExtiLine, GpioLine, TriggerEdge},
    gpio::{
        Analog, Floating, Input, Output, PushPull, Speed,
        gpioa::{PA2, PA3, PA5, PA6, PA7, PA8},
        gpiob::{PB0, PB7},
    },
    pac::{self, Peripherals, SPI1, USART1},
    prelude::*,
    rcc,
    serial::{self, Serial},
    spi::{self, Spi},
    syscfg::SYSCFG,
    usb::{USB, UsbBus, UsbBusType},
};
use usb_device::bus::UsbBusAllocator;

use crate::{
    Mono,
    constants::{FIFO_WATERMARK, LIS3DH_SPI_HZ, SENSOR_ODR, SENSOR_SCALE, SYSCLK_HZ, UART1_BAUD},
    lis3dh::Lis3dh,
};

pub type Lis3dhSpi = Spi<SPI1, (PA5<Analog>, PA6<Analog>, PA7<Analog>)>;
pub type Lis3dhCs = PA8<Output<PushPull>>;
pub type Sensor = Lis3dh<Lis3dhSpi, Lis3dhCs>;
pub type StatusLed = PB0<Output<PushPull>>;
pub type Int1Pin = PA2<Input<Floating>>;
pub type Int2Pin = PA3<Input<Floating>>;
pub type VbusSensePin = PB7<Input<Floating>>;
pub type Uart1 = Serial<USART1>;

/// EXTI line number for LIS3DH INT1 (`PA2`).
pub const INT1_EXTI_LINE: u8 = 2;

/// Collection of initialized board peripherals for DPLS_DP_Vibron (STM32L052K8Tx).
pub struct Hardware {
    pub sensor: Option<Sensor>,
    pub int1: Int1Pin,
    pub _int2: Int2Pin,
    pub uart1: Uart1,
    pub usb: USB,
    pub led: StatusLed,
    pub _vbus_sense: VbusSensePin,
}

impl Hardware {
    pub fn init(core: CortexPeripherals, dp: Peripherals) -> Self {
        // STM32L052 resets into Vcore Range 2 (1.5V) with 0 Flash wait states (max 8 MHz).
        // Switch to Vcore Range 1 (1.8V) + 1 WS + prefetch BEFORE raising SYSCLK to 16 MHz
        // and BEFORE enabling HSI48/USB (which also requires Vcore Range 1 per RM0376 §6.1.3).
        // Also enable DBG_SLEEP so SWD/RTT stays attached across `wfi()`.
        configure_power_flash_and_debug(&dp.RCC, &dp.PWR, &dp.FLASH, &dp.DBG);

        // 16 MHz internal HSI16 system clock (no external crystal on board).
        let mut rcc = dp.RCC.freeze(rcc::Config::hsi16());
        rtt_target::rprintln!("Clocks: Vcore Range 1, HSI16=16MHz");

        let mut syscfg = SYSCFG::new(dp.SYSCFG, &mut rcc);

        // Enable HSI48 + CRS for crystal-less Full-Speed USB.
        let hsi48 = rcc.enable_hsi48(&mut syscfg, dp.CRS);
        // Fix CRS sync source to USB SOF (0b10): stm32l0xx-hal 0.10.0 sets SYNCSRC=0b01 (LSE),
        // which does not exist on this PCB (PC14/PC15 are unconnected).
        configure_crs_usb_sof();
        rtt_target::rprintln!("Clocks: HSI48 + CRS(USB SOF) ready");

        // Start RTIC SysTick monotonic (1 kHz / 1 ms resolution).
        Mono::start(core.SYST, SYSCLK_HZ);

        let gpioa = dp.GPIOA.split(&mut rcc);
        let gpiob = dp.GPIOB.split(&mut rcc);

        // Keep DPLS_TX (PA0) driven LOW so transistor Q1 (BC817) stays off.
        let mut dpls_tx = gpioa.pa0.into_push_pull_output();
        let _ = dpls_tx.set_low();

        // Status LED D1 on PB0 (active HIGH via R2 510 Ohm).
        let mut led = gpiob.pb0.into_push_pull_output();
        let _ = led.set_low();

        // VBUS sensing pin PB7 (note: R15=100k / R14=47k gives ~1.6V, so not used to hard-gate USB).
        let vbus_sense = gpiob.pb7.into_floating_input();

        // UART1 on PA9 (TX) / PA10 (RX) -> J2 header (for RS-485 converter at 38,400 bps).
        let uart_cfg = serial::Config::default().baudrate(UART1_BAUD.Bd());
        let uart1 = dp
            .USART1
            .usart(gpioa.pa9, gpioa.pa10, uart_cfg, &mut rcc)
            .expect("USART1 config");

        // USB Full-Speed on PA11 (D-) / PA12 (D+) with internal D+ pull-up.
        let usb = USB::new(dp.USB, gpioa.pa11, gpioa.pa12, hsi48);

        // LIS3DH INT1 (PA2) and INT2 (PA3).
        let int1 = gpioa.pa2.into_floating_input();
        let int2 = gpioa.pa3.into_floating_input();

        // SPI1 on PA5 (SCK), PA6 (MISO), PA7 (MOSI) + PA8 (CS) for LIS3DH.
        // Drive CS HIGH before enabling SPI1 so LIS3DH never sees a startup glitch.
        let mut cs = gpioa.pa8.into_push_pull_output().set_speed(Speed::High);
        let _ = cs.set_high();
        let spi1 = dp.SPI1.spi(
            (gpioa.pa5, gpioa.pa6, gpioa.pa7),
            spi::MODE_3,
            LIS3DH_SPI_HZ.Hz(),
            &mut rcc,
        );

        // LIS3DH requires up to 5 ms boot time after power-on before SPI registers are ready.
        cortex_m::asm::delay(SYSCLK_HZ / 100);

        // Initialize LIS3DH and configure Stream FIFO + INT1 watermark.
        let sensor = match Lis3dh::new(spi1, cs) {
            Ok(mut dev) => {
                rtt_target::rprintln!("LIS3DH detected (WHO_AM_I = 0x33)");
                match dev.configure_fifo_stream(SENSOR_ODR, SENSOR_SCALE, FIFO_WATERMARK) {
                    Ok(()) => {
                        rtt_target::rprintln!(
                            "LIS3DH configured: ODR={}Hz, FS=+/-{}g, FIFO WTM={}",
                            SENSOR_ODR.hz(),
                            SENSOR_SCALE.g(),
                            FIFO_WATERMARK
                        );
                        Some(dev)
                    }
                    Err(e) => {
                        rtt_target::rprintln!("LIS3DH config failed: {:?}", e);
                        None
                    }
                }
            }
            Err(e) => {
                rtt_target::rprintln!("LIS3DH init failed: {:?}", e);
                None
            }
        };

        // Route PA2 (INT1) rising edge to EXTI2_3 interrupt only after sensor is configured.
        let mut exti = Exti::new(dp.EXTI);
        if let Some(line) = GpioLine::from_raw_line(INT1_EXTI_LINE) {
            Exti::unpend(line);
            if sensor.is_some() {
                exti.listen_gpio(&mut syscfg, int1.port(), line, TriggerEdge::Rising);
            }
        }

        Self {
            sensor,
            int1,
            _int2: int2,
            uart1,
            usb,
            led,
            _vbus_sense: vbus_sense,
        }
    }

    /// Creates a `UsbBusAllocator` inside caller-provided static storage.
    pub fn into_usb_bus(usb: USB) -> UsbBusAllocator<UsbBusType> {
        UsbBus::new(usb)
    }
}

/// Switches Vcore regulator to Range 1 (1.8 V), sets 1 Flash wait state + prefetch,
/// and enables DBG_SLEEP so SWD/RTT remains stable across `wfi()`.
#[allow(unsafe_code)]
fn configure_power_flash_and_debug(
    rcc: &pac::RCC,
    pwr: &pac::PWR,
    flash: &pac::FLASH,
    dbg: &pac::DBG,
) {
    // Enable PWR and DBG peripheral clocks.
    rcc.apb1enr.modify(|_, w| w.pwren().set_bit());
    rcc.apb2enr.modify(|_, w| w.dbgen().set_bit());

    // Keep SWD/RTT debug interface clocked during Sleep (`wfi()`).
    dbg.cr.modify(|_, w| {
        w.dbg_sleep()
            .enabled()
            .dbg_stop()
            .enabled()
            .dbg_standby()
            .enabled()
    });

    // Switch Vcore to Range 1 (VOS = 0b01, 1.8 V) per RM0376 §6.1.5.
    while pwr.csr.read().vosf().bit_is_set() {}
    // SAFETY: `0b01` is the documented Vcore Range 1 bit pattern.
    pwr.cr.modify(|_, w| unsafe { w.vos().bits(0b01) });
    while pwr.csr.read().vosf().bit_is_set() {}

    // Configure 1 Flash wait state + prefetch buffer before increasing SYSCLK.
    flash.acr.modify(|_, w| w.latency().ws1().prften().enabled());
    while !flash.acr.read().latency().is_ws1() {}
}

/// Switches CRS synchronization source from LSE (`0b01`) to USB SOF (`0b10`) for crystal-less USB.
/// Per RM0376 §8.6.2, `CRS_CFGR` can only be written while `CRS_CR.CEN == 0`.
#[allow(unsafe_code)]
fn configure_crs_usb_sof() {
    // SAFETY: Single-core init before interrupts/USB start; CRS clock is already enabled.
    unsafe {
        let crs = &*pac::CRS::ptr();
        crs.cr
            .modify(|_, w| w.autotrimen().clear_bit().cen().clear_bit());
        crs.cfgr.modify(|_, w| w.syncsrc().bits(0b10));
        crs.cr
            .modify(|_, w| w.autotrimen().set_bit().cen().set_bit());
    }
}
