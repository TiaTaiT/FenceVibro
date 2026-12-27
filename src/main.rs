#![deny(unsafe_code)]
#![no_main]
#![no_std]

mod constants;
mod hardware;
mod lis3dh;
mod protocol;

use panic_rtt_target as _;
use rtic_monotonics::systick::prelude::*;

use crate::constants::MONO_TICK_HZ;

systick_monotonic!(Mono, MONO_TICK_HZ);

#[rtic::app(
    device = stm32l0xx_hal::pac,
    peripherals = true,
    dispatchers = [TIM2, TIM6_DAC]
)]
mod app {
    use heapless::spsc::{Consumer, Producer, Queue};
    use rtic_monotonics::{Monotonic, fugit::ExtU32};
    use rtt_target::{ChannelMode, rprintln, rtt_init_print};
    use static_cell::StaticCell;
    use stm32l0xx_hal::{
        exti::{Exti, ExtiLine, GpioLine},
        prelude::*,
        serial,
        usb::UsbBusType,
    };
    use usb_device::{
        bus::UsbBusAllocator,
        device::{UsbDevice, UsbDeviceBuilder, UsbDeviceState, UsbVidPid},
    };
    use usbd_serial::{SerialPort, USB_CLASS_CDC};

    use crate::{
        Mono,
        constants::{
            MAX_BATCH_SAMPLES, RTT_BUFFER_SIZE, SENSOR_ODR, SENSOR_SCALE, UART_TX_QUEUE_CAP,
            USB_MANUFACTURER, USB_PID, USB_PRODUCT, USB_SERIAL_NUMBER, USB_TX_QUEUE_CAP, USB_VID,
        },
        hardware::{Hardware, INT1_EXTI_LINE, Int1Pin, Sensor, StatusLed, Uart1},
        lis3dh::Sample,
        protocol::{MAX_PACKET_LEN, encode_batch},
    };

    #[shared]
    struct Shared {
        uart1: Uart1,
        usb_configured: bool,
        sensor_ok: bool,
        stats: Stats,
    }

    #[local]
    struct Local {
        sensor: Option<Sensor>,
        int1: Int1Pin,
        led: StatusLed,
        usb_dev: UsbDevice<'static, UsbBusType>,
        usb_serial: SerialPort<'static, UsbBusType>,
        usb_staging: UsbTxStaging,
        uart_prod: Producer<'static, u8, UART_TX_QUEUE_CAP>,
        uart_cons: Consumer<'static, u8, UART_TX_QUEUE_CAP>,
        usb_prod: Producer<'static, u8, USB_TX_QUEUE_CAP>,
        usb_cons: Consumer<'static, u8, USB_TX_QUEUE_CAP>,
        seq: u16,
    }

    /// Holds one in-flight Full-Speed USB bulk packet (<=64 B) across partial writes.
    pub struct UsbTxStaging {
        buf: [u8; 64],
        pos: usize,
        len: usize,
    }

    impl UsbTxStaging {
        const fn new() -> Self {
            Self {
                buf: [0u8; 64],
                pos: 0,
                len: 0,
            }
        }

        fn clear(&mut self) {
            self.pos = 0;
            self.len = 0;
        }
    }

    #[derive(Default, Clone, Copy)]
    pub struct Stats {
        pub packets_sent: u32,
        pub fifo_overruns: u32,
        pub uart_drops: u32,
        pub usb_drops: u32,
    }

    #[init]
    fn init(cx: init::Context) -> (Shared, Local) {
        static USB_BUS: StaticCell<UsbBusAllocator<UsbBusType>> = StaticCell::new();
        static UART_TX_Q: StaticCell<Queue<u8, UART_TX_QUEUE_CAP>> = StaticCell::new();
        static USB_TX_Q: StaticCell<Queue<u8, USB_TX_QUEUE_CAP>> = StaticCell::new();

        rtt_init_print!(ChannelMode::NoBlockSkip, RTT_BUFFER_SIZE);
        rprintln!("=== DPLS Vibron (STM32L052K8Tx) booting ===");

        let hw = Hardware::init(cx.core, cx.device);
        let sensor_ok = hw.sensor.is_some();

        let usb_bus = USB_BUS.init(Hardware::into_usb_bus(hw.usb));
        let usb_serial = SerialPort::new(usb_bus);
        let usb_dev = UsbDeviceBuilder::new(usb_bus, UsbVidPid(USB_VID, USB_PID))
            .manufacturer(USB_MANUFACTURER)
            .product(USB_PRODUCT)
            .serial_number(USB_SERIAL_NUMBER)
            .device_class(USB_CLASS_CDC)
            .build();

        let (uart_prod, uart_cons) = UART_TX_Q.init(Queue::new()).split();
        let (usb_prod, usb_cons) = USB_TX_Q.init(Queue::new()).split();

        heartbeat::spawn().ok();

        // If INT1 is already high before EXTI armed, pend once to drain FIFO immediately.
        if sensor_ok
            && hw.int1.is_high().unwrap_or(false)
            && let Some(line) = GpioLine::from_raw_line(INT1_EXTI_LINE)
        {
            Exti::pend(line);
        }

        rprintln!("Init complete, entering RTIC scheduler");

        (
            Shared {
                uart1: hw.uart1,
                usb_configured: false,
                sensor_ok,
                stats: Stats::default(),
            },
            Local {
                sensor: hw.sensor,
                int1: hw.int1,
                led: hw.led,
                usb_dev,
                usb_serial,
                usb_staging: UsbTxStaging::new(),
                uart_prod,
                uart_cons,
                usb_prod,
                usb_cons,
                seq: 0,
            },
        )
    }

    /// USB Full-Speed interrupt: keeps CDC-ACM alive and drains queued packets to host.
    #[task(
        binds = USB,
        priority = 3,
        shared = [usb_configured],
        local = [usb_dev, usb_serial, usb_staging, usb_cons]
    )]
    fn usb_irq(mut cx: usb_irq::Context) {
        let dev = cx.local.usb_dev;
        let serial = cx.local.usb_serial;
        let staging = cx.local.usb_staging;
        let usb_cons = cx.local.usb_cons;

        if dev.poll(&mut [serial]) {
            // Drain any incoming host bytes so RX endpoint never stalls.
            let mut rx_buf = [0u8; 32];
            let _ = serial.read(&mut rx_buf);
        }

        let is_ready = dev.state() == UsbDeviceState::Configured;
        cx.shared.usb_configured.lock(|c| *c = is_ready);

        if !is_ready {
            // Discard stale queued bytes while disconnected.
            staging.clear();
            while usb_cons.dequeue().is_some() {}
            return;
        }

        drain_usb_tx(serial, staging, usb_cons);
    }

    /// USART1 TXE interrupt: streams queued bytes out over UART1 (38,400 bps -> RS-485).
    #[task(
        binds = USART1,
        priority = 2,
        shared = [uart1],
        local = [uart_cons]
    )]
    fn usart1_irq(mut cx: usart1_irq::Context) {
        let uart_cons = cx.local.uart_cons;

        cx.shared.uart1.lock(|uart| {
            // Clear any RX errors if line noise hits RX pin.
            uart.clear_errors();

            if let Some(&byte) = uart_cons.peek() {
                if uart.write(byte).is_ok() {
                    let _ = uart_cons.dequeue();
                }
            } else {
                uart.unlisten(serial::Event::Txe);
            }
        });
    }

    /// LIS3DH INT1 (PA2) watermark interrupt: drains FIFO, encodes binary frame, queues to UART1 & USB.
    #[task(
        binds = EXTI2_3,
        priority = 1,
        shared = [uart1, usb_configured, stats],
        local = [sensor, int1, uart_prod, usb_prod, seq]
    )]
    fn lis3dh_irq(mut cx: lis3dh_irq::Context) {
        let exti_line = GpioLine::from_raw_line(INT1_EXTI_LINE);
        if let Some(line) = exti_line {
            if !Exti::is_pending(line) {
                return;
            }
            Exti::unpend(line);
        }

        let Some(sensor) = cx.local.sensor.as_mut() else {
            return;
        };

        // Drain FIFO while INT1 watermark is asserted (bounded so higher-priority tasks stay snappy).
        for _ in 0..2 {
            let mut samples = [Sample::default(); MAX_BATCH_SAMPLES];
            let (count, overrun) = match sensor.drain_fifo(&mut samples) {
                Ok(res) => res,
                Err(e) => {
                    rprintln!("LIS3DH SPI read error: {:?}", e);
                    return;
                }
            };

            if count == 0 {
                break;
            }

            let ts_ms = Mono::now().duration_since_epoch().to_millis();
            let seq = *cx.local.seq;
            *cx.local.seq = seq.wrapping_add(1);

            let mut frame = [0u8; MAX_PACKET_LEN];
            let frame_len = encode_batch(
                &mut frame,
                SENSOR_ODR,
                SENSOR_SCALE,
                overrun,
                seq,
                ts_ms,
                &samples[..count],
            );
            let payload = &frame[..frame_len];

            // 1. Enqueue entire packet to UART1 (atomic all-or-nothing so RS-485 never gets torn frames).
            let uart_dropped = !enqueue_packet(cx.local.uart_prod, payload);
            if !uart_dropped {
                cx.shared.uart1.lock(|uart| {
                    uart.listen(serial::Event::Txe);
                });
            }

            // 2. Enqueue entire packet to USB CDC-ACM if host is configured.
            let usb_ready = cx.shared.usb_configured.lock(|c| *c);
            let mut usb_dropped = false;
            if usb_ready {
                if enqueue_packet(cx.local.usb_prod, payload) {
                    // Kick USB interrupt to transmit promptly instead of waiting for next SOF/IN.
                    rtic::pend(stm32l0xx_hal::pac::Interrupt::USB);
                } else {
                    usb_dropped = true;
                }
            }

            cx.shared.stats.lock(|st| {
                st.packets_sent = st.packets_sent.wrapping_add(1);
                if overrun {
                    st.fifo_overruns = st.fifo_overruns.wrapping_add(1);
                }
                if uart_dropped {
                    st.uart_drops = st.uart_drops.wrapping_add(1);
                }
                if usb_dropped {
                    st.usb_drops = st.usb_drops.wrapping_add(1);
                }
            });

            if cx.local.int1.is_low().unwrap_or(true) {
                break;
            }
        }

        // Edge-triggered EXTI safety: if INT1 remained high, re-pend so we never miss a batch.
        if cx.local.int1.is_high().unwrap_or(false)
            && let Some(line) = exti_line
        {
            Exti::pend(line);
        }
    }

    /// Periodic LED heartbeat and RTT telemetry summary.
    #[task(
        priority = 1,
        shared = [usb_configured, sensor_ok, stats],
        local = [led]
    )]
    async fn heartbeat(mut cx: heartbeat::Context) {
        let mut ticks: u32 = 0;

        loop {
            let sensor_ok = cx.shared.sensor_ok.lock(|ok| *ok);
            let usb_up = cx.shared.usb_configured.lock(|up| *up);

            // Blink pattern:
            // - Rapid (150 ms): LIS3DH initialization fault
            // - Medium (500 ms): Running + USB host connected
            // - Slow (1000 ms): Running (UART-only / USB disconnected)
            let half_period_ms = if !sensor_ok {
                150
            } else if usb_up {
                500
            } else {
                1000
            };

            let _ = cx.local.led.toggle();
            Mono::delay(half_period_ms.millis()).await;

            ticks = ticks.wrapping_add(1);
            if ticks == 1 || ticks.is_multiple_of(10) {
                let st = cx.shared.stats.lock(|s| *s);
                rprintln!(
                    "pkts={} ovr={} uart_drop={} usb_drop={} usb={}",
                    st.packets_sent,
                    st.fifo_overruns,
                    st.uart_drops,
                    st.usb_drops,
                    if usb_up { "up" } else { "down" }
                );
            }
        }
    }

    #[idle]
    fn idle(_cx: idle::Context) -> ! {
        loop {
            // Avoid `wfi()` because STM32L0 Sleep mode disturbs ST-LINK V2 / probe-rs RTT polling.
            cortex_m::asm::nop();
        }
    }

    /// Pushes a complete packet into an SPSC queue only if the entire packet fits.
    fn enqueue_packet<const N: usize>(prod: &mut Producer<'static, u8, N>, data: &[u8]) -> bool {
        let free = prod.capacity().saturating_sub(prod.len());
        if free < data.len() {
            return false;
        }
        for &b in data {
            let _ = prod.enqueue(b);
        }
        true
    }

    /// Drains queued bytes into the USB CDC-ACM IN endpoint in <=64-byte chunks without blocking
    /// or losing bytes on partial writes / `WouldBlock`.
    fn drain_usb_tx<const N: usize>(
        serial: &mut SerialPort<'static, UsbBusType>,
        staging: &mut UsbTxStaging,
        cons: &mut Consumer<'static, u8, N>,
    ) {
        loop {
            if staging.pos >= staging.len {
                staging.pos = 0;
                staging.len = 0;
                while staging.len < staging.buf.len() {
                    let Some(b) = cons.dequeue() else {
                        break;
                    };
                    staging.buf[staging.len] = b;
                    staging.len += 1;
                }
                if staging.len == 0 {
                    break;
                }
            }

            match serial.write(&staging.buf[staging.pos..staging.len]) {
                Ok(0) => break,
                Ok(written) => {
                    staging.pos += written;
                    if staging.pos < staging.len {
                        break;
                    }
                }
                Err(usb_device::UsbError::WouldBlock) => break,
                Err(_) => {
                    staging.clear();
                    break;
                }
            }
        }
    }
}
