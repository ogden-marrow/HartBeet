#![no_std]
#![no_main]

mod ld2450;

use core::fmt::Write as _;
use cyw43::JoinOptions;
use cyw43_pio::{DEFAULT_CLOCK_DIVIDER, PioSpi};
use embassy_executor::Spawner;
use embassy_net::tcp::TcpSocket;
use embassy_net::udp::{PacketMetadata, UdpSocket};
use embassy_net::{Config, IpAddress, Ipv4Address, Stack, StackResources};
use embassy_rp::bind_interrupts;
use embassy_rp::clocks::RoscRng;
use embassy_rp::gpio::{Level, Output};
use embassy_rp::peripherals::{DMA_CH0, PIO0, UART0, USB};
use embassy_rp::pio::{InterruptHandler as PioInterruptHandler, Pio};
use embassy_rp::rom_data::reset_to_usb_boot;
use embassy_rp::uart::{BufferedInterruptHandler, BufferedUart, BufferedUartRx, Config as UartConfig};
use embassy_rp::usb::{Driver as UsbDriver, InterruptHandler as UsbInterruptHandler};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_sync::mutex::Mutex;
use embassy_time::{Duration, Timer};
use embassy_usb::class::cdc_acm::{CdcAcmClass, Receiver, Sender, State as CdcState};
use embassy_usb::{Builder, Config as UsbConfig, UsbDevice};
use embedded_io_async::Read as _;
use ld2450::{FrameSync, RadarFrame};
use panic_halt as _;
use static_cell::StaticCell;

const WIFI_SSID: &str = match option_env!("WIFI_SSID") {
    Some(s) => s,
    None => "YOUR_WIFI_SSID",
};
const WIFI_PASSWORD: &str = match option_env!("WIFI_PASSWORD") {
    Some(s) => s,
    None => "YOUR_WIFI_PASSWORD",
};

const HTML_PAGE: &str = include_str!("ui.html");

static LOG_CH: Channel<CriticalSectionRawMutex, &'static str, 16> = Channel::new();

static IP_U32: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);

static RADAR_STATE: Mutex<CriticalSectionRawMutex, RadarFrame> = Mutex::new(RadarFrame {
    targets: [ld2450::Target {
        active: false,
        x_mm: 0,
        y_mm: 0,
        speed_cms: 0,
    }; 3],
    frame_count: 0,
    byte_count: 0,
    uart_errors: 0,
    last_bytes: [0; 8],
});

fn log_msg(msg: &'static str) {
    let _ = LOG_CH.try_send(msg);
}

bind_interrupts!(struct Irqs {
    PIO0_IRQ_0 => PioInterruptHandler<PIO0>;
    UART0_IRQ => BufferedInterruptHandler<UART0>;
    DMA_IRQ_0 => embassy_rp::dma::InterruptHandler<DMA_CH0>;
    USBCTRL_IRQ => UsbInterruptHandler<USB>;
});

#[embassy_executor::task]
async fn usb_task(mut usb: UsbDevice<'static, UsbDriver<'static, USB>>) -> ! {
    usb.run().await
}

#[embassy_executor::task]
async fn usb_tx_task(mut sender: Sender<'static, UsbDriver<'static, USB>>) -> ! {
    let mut line_buf = [0u8; 128];
    loop {
        match embassy_futures::select::select(
            LOG_CH.receive(),
            Timer::after(Duration::from_secs(1)),
        )
        .await
        {
            embassy_futures::select::Either::First(msg) => {
                if sender.dtr() {
                    let _ = sender.write_packet(msg.as_bytes()).await;
                }
            }
            embassy_futures::select::Either::Second(()) => {
                if sender.dtr() {
                    let s = *RADAR_STATE.lock().await;
                    let ip = IP_U32.load(core::sync::atomic::Ordering::Relaxed).to_be_bytes();
                    let mut w = BufWriter::new(&mut line_buf);
                    let _ = write!(
                        w,
                        "STATUS ip={}.{}.{}.{} frames={} bytes={} err={} last={:02x}{:02x}{:02x}{:02x}\r\n",
                        ip[0], ip[1], ip[2], ip[3],
                        s.frame_count, s.byte_count, s.uart_errors,
                        s.last_bytes[4], s.last_bytes[5], s.last_bytes[6], s.last_bytes[7]
                    );
                    let _ = sender.write_packet(&w.buf[..w.len]).await;
                }
            }
        }
    }
}

#[embassy_executor::task]
async fn usb_rx_task(mut receiver: Receiver<'static, UsbDriver<'static, USB>>) -> ! {
    let mut buf = [0u8; 64];
    loop {
        receiver.wait_connection().await;
        loop {
            match receiver.read_packet(&mut buf).await {
                Ok(n) => {
                    if buf[..n].iter().any(|&b| b == b'B' || b == b'b') {
                        Timer::after(Duration::from_millis(50)).await;
                        reset_to_usb_boot(0, 0);
                    }
                }
                Err(_) => break,
            }
        }
    }
}

#[embassy_executor::task]
async fn cyw43_task(
    runner: cyw43::Runner<'static, cyw43::SpiBus<Output<'static>, PioSpi<'static, PIO0, 0>>>,
) -> ! {
    runner.run().await
}

#[embassy_executor::task]
async fn net_task(mut runner: embassy_net::Runner<'static, cyw43::NetDriver<'static>>) -> ! {
    runner.run().await
}

fn contains_heartbeat_local(pkt: &[u8]) -> bool {
    // DNS wire-format name: \x09heartbeat\x05local\x00
    const NEEDLE: &[u8] = b"\x09heartbeat\x05local\x00";
    pkt.windows(NEEDLE.len())
        .any(|w| w.eq_ignore_ascii_case(NEEDLE))
}

#[embassy_executor::task]
async fn mdns_task(stack: Stack<'static>, ip: [u8; 4]) -> ! {
    let mdns_ip = Ipv4Address::new(224, 0, 0, 251);
    let _ = stack.join_multicast_group(IpAddress::Ipv4(mdns_ip));

    let mut rx_meta = [PacketMetadata::EMPTY; 4];
    let mut rx_buf = [0u8; 512];
    let mut tx_meta = [PacketMetadata::EMPTY; 4];
    let mut tx_buf = [0u8; 128];
    let mut socket = UdpSocket::new(stack, &mut rx_meta, &mut rx_buf, &mut tx_meta, &mut tx_buf);
    let _ = socket.bind(5353);

    // Standard mDNS response answering `heartbeat.local` A record (TTL 120s)
    let mut resp = [0u8; 43];
    // Header: ID=0, Flags=0x8400 (Response, Authoritative), QDCOUNT=0, ANCOUNT=1, NSCOUNT=0, ARCOUNT=0
    resp[2] = 0x84;
    resp[7] = 0x01;
    // Name: \x09heartbeat\x05local\x00 (17 bytes, offset 12..29)
    resp[12..29].copy_from_slice(b"\x09heartbeat\x05local\x00");
    // Type A (1), Class IN + cache-flush (0x8001), TTL=120s, RDLENGTH=4, RDATA=ip
    resp[29..39].copy_from_slice(&[0x00, 0x01, 0x80, 0x01, 0x00, 0x00, 0x00, 120, 0x00, 0x04]);
    resp[39..43].copy_from_slice(&ip);

    let dest = (IpAddress::Ipv4(mdns_ip), 5353);
    let _ = socket.send_to(&resp, dest).await;

    let mut pkt = [0u8; 512];
    loop {
        if let Ok((n, _from)) = socket.recv_from(&mut pkt).await {
            if n > 12 && (pkt[2] & 0x80) == 0 && contains_heartbeat_local(&pkt[..n]) {
                let _ = socket.send_to(&resp, dest).await;
            }
        }
    }
}

#[embassy_executor::task]
async fn uart_task(mut rx: BufferedUartRx) -> ! {
    let mut sync = FrameSync::new();
    let mut buf = [0u8; 64];

    loop {
        match rx.read(&mut buf).await {
            Ok(n) => {
                let mut state = RADAR_STATE.lock().await;
                state.byte_count = state.byte_count.wrapping_add(n as u32);
                for &b in &buf[..n] {
                    state.last_bytes.rotate_left(1);
                    state.last_bytes[7] = b;
                    if let Some(targets) = sync.push(b) {
                        state.targets = targets;
                        state.frame_count = state.frame_count.wrapping_add(1);
                    }
                }
            }
            Err(_) => {
                {
                    let mut state = RADAR_STATE.lock().await;
                    state.uart_errors = state.uart_errors.wrapping_add(1);
                }
                Timer::after(Duration::from_millis(1)).await;
            }
        }
    }
}

struct BufWriter<'a> {
    buf: &'a mut [u8],
    len: usize,
}

impl<'a> BufWriter<'a> {
    fn new(buf: &'a mut [u8]) -> Self {
        Self { buf, len: 0 }
    }
}

impl core::fmt::Write for BufWriter<'_> {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        let bytes = s.as_bytes();
        let avail = self.buf.len() - self.len;
        if bytes.len() > avail {
            return Err(core::fmt::Error);
        }
        self.buf[self.len..self.len + bytes.len()].copy_from_slice(bytes);
        self.len += bytes.len();
        Ok(())
    }
}

async fn write_all(socket: &mut TcpSocket<'_>, mut data: &[u8]) {
    while !data.is_empty() {
        match socket.write(data).await {
            Ok(0) | Err(_) => break,
            Ok(n) => data = &data[n..],
        }
    }
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let p = embassy_rp::init(Default::default());
    let mut rng = RoscRng;

    // USB CDC-ACM serial console + 'B' command to reboot into BOOTSEL
    let usb_driver = UsbDriver::new(p.USB, Irqs);
    let mut usb_cfg = UsbConfig::new(0x2e8a, 0x000a);
    usb_cfg.manufacturer = Some("HartBeet");
    usb_cfg.product = Some("Pico WH Heartbeat Sensor");
    usb_cfg.serial_number = Some("HB0001");

    static CONFIG_DESC: StaticCell<[u8; 256]> = StaticCell::new();
    static BOS_DESC: StaticCell<[u8; 256]> = StaticCell::new();
    static CONTROL_BUF: StaticCell<[u8; 64]> = StaticCell::new();
    static CDC_STATE: StaticCell<CdcState> = StaticCell::new();

    let mut builder = Builder::new(
        usb_driver,
        usb_cfg,
        CONFIG_DESC.init([0; 256]),
        BOS_DESC.init([0; 256]),
        &mut [],
        CONTROL_BUF.init([0; 64]),
    );
    let cdc = CdcAcmClass::new(&mut builder, CDC_STATE.init(CdcState::new()), 64);
    let (usb_tx, usb_rx) = cdc.split();
    let usb = builder.build();

    spawner.spawn(usb_task(usb).unwrap());
    spawner.spawn(usb_tx_task(usb_tx).unwrap());
    spawner.spawn(usb_rx_task(usb_rx).unwrap());

    Timer::after(Duration::from_millis(500)).await;
    log_msg("BOOT\r\n");

    // Buffered UART0 on GP0 (TX) / GP1 (RX) at 256000 baud for HLK-LD2450
    let mut uart_cfg = UartConfig::default();
    uart_cfg.baudrate = 256_000;
    static TX_BUF: StaticCell<[u8; 32]> = StaticCell::new();
    static RX_BUF: StaticCell<[u8; 256]> = StaticCell::new();
    let uart = BufferedUart::new(
        p.UART0,
        p.PIN_0,
        p.PIN_1,
        Irqs,
        TX_BUF.init([0; 32]),
        RX_BUF.init([0; 256]),
        uart_cfg,
    );
    let (_tx, rx) = uart.split();

    // CYW43439 Wi-Fi on Pico WH (using properly null-terminated nvram.bin)
    static FW: cyw43::Aligned<cyw43::A4, [u8; 231077]> =
        cyw43::Aligned(*cyw43_firmware::CYW43_43439A0);
    let nvram = cyw43::aligned_bytes!(concat!(env!("OUT_DIR"), "/nvram.bin"));

    let pwr = Output::new(p.PIN_23, Level::Low);
    let cs = Output::new(p.PIN_25, Level::High);
    let mut pio = Pio::new(p.PIO0, Irqs);
    let spi = PioSpi::new(
        &mut pio.common,
        pio.sm0,
        DEFAULT_CLOCK_DIVIDER,
        pio.irq0,
        cs,
        p.PIN_24,
        p.PIN_29,
        embassy_rp::dma::Channel::new(p.DMA_CH0, Irqs),
    );

    log_msg("CYW43_NEW\r\n");
    static STATE: StaticCell<cyw43::State> = StaticCell::new();
    let state = STATE.init(cyw43::State::new());
    let (net_device, mut control, runner) = cyw43::new(state, pwr, spi, &FW, nvram).await;
    spawner.spawn(cyw43_task(runner).unwrap());

    log_msg("CYW43_INIT\r\n");
    control.init(cyw43_firmware::CYW43_43439A0_CLM).await;
    control
        .set_power_management(cyw43::PowerManagementMode::None)
        .await;

    // Network stack with DHCP
    static RESOURCES: StaticCell<StackResources<5>> = StaticCell::new();
    let seed = rng.next_u64();
    let (stack, runner) = embassy_net::new(
        net_device,
        Config::dhcpv4(Default::default()),
        RESOURCES.init(StackResources::new()),
        seed,
    );
    spawner.spawn(net_task(runner).unwrap());

    // Start UART reader immediately so radar frames flow even while waiting for DHCP
    spawner.spawn(uart_task(rx).unwrap());

    // Join Wi-Fi (LED stays off/blinking until both Wi-Fi AND DHCP are ready)
    log_msg("WIFI_JOINING\r\n");
    loop {
        control.gpio_set(0, false).await;
        match control
            .join(WIFI_SSID, JoinOptions::new(WIFI_PASSWORD.as_bytes()))
            .await
        {
            Ok(_) => break,
            Err(_) => {
                log_msg("WIFI_RETRY\r\n");
                control.gpio_set(0, true).await;
                Timer::after(Duration::from_millis(250)).await;
            }
        }
    }

    log_msg("DHCP_WAIT\r\n");
    let mut led = false;
    while !stack.is_config_up() {
        led = !led;
        control.gpio_set(0, led).await;
        Timer::after(Duration::from_millis(200)).await;
    }
    control.gpio_set(0, true).await;
    if let Some(cfg) = stack.config_v4() {
        let octets = cfg.address.address().octets();
        IP_U32.store(u32::from_be_bytes(octets), core::sync::atomic::Ordering::Relaxed);
        spawner.spawn(mdns_task(stack, octets).unwrap());
    }
    log_msg("HTTP_READY\r\n");

    // Simple HTTP/1.1 server on port 80
    let mut rx_buf = [0u8; 1024];
    let mut tx_buf = [0u8; 4096];
    let mut req_buf = [0u8; 512];
    let mut json_buf = [0u8; 512];

    loop {
        let mut socket = TcpSocket::new(stack, &mut rx_buf, &mut tx_buf);
        socket.set_timeout(Some(Duration::from_secs(5)));

        if socket.accept(80).await.is_err() {
            continue;
        }

        let n = match socket.read(&mut req_buf).await {
            Ok(0) | Err(_) => {
                socket.close();
                continue;
            }
            Ok(n) => n,
        };

        let req = core::str::from_utf8(&req_buf[..n]).unwrap_or("");
        if req.starts_with("GET /api/bootsel") {
            let body = b"Rebooting to BOOTSEL...\n";
            let mut hdr_buf = [0u8; 160];
            let mut hw = BufWriter::new(&mut hdr_buf);
            let _ = write!(
                hw,
                "HTTP/1.1 200 OK\r\nContent-Type: text/plain\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
                body.len()
            );
            write_all(&mut socket, &hw.buf[..hw.len]).await;
            write_all(&mut socket, body).await;
            let _ = socket.flush().await;
            socket.close();
            Timer::after(Duration::from_millis(100)).await;
            reset_to_usb_boot(0, 0);
        } else if req.starts_with("GET /api/targets") {
            let snapshot = *RADAR_STATE.lock().await;
            let mut w = BufWriter::new(&mut json_buf);
            let _ = write!(
                w,
                "{{\"frames\":{},\"bytes\":{},\"errors\":{},\"last\":\"{:02x}{:02x}{:02x}{:02x}{:02x}{:02x}{:02x}{:02x}\",\"targets\":[",
                snapshot.frame_count,
                snapshot.byte_count,
                snapshot.uart_errors,
                snapshot.last_bytes[0],
                snapshot.last_bytes[1],
                snapshot.last_bytes[2],
                snapshot.last_bytes[3],
                snapshot.last_bytes[4],
                snapshot.last_bytes[5],
                snapshot.last_bytes[6],
                snapshot.last_bytes[7],
            );
            let mut first = true;
            for t in snapshot.targets {
                if t.active {
                    if !first {
                        let _ = write!(w, ",");
                    }
                    first = false;
                    let _ = write!(
                        w,
                        "{{\"x\":{},\"y\":{},\"speed\":{}}}",
                        t.x_mm, t.y_mm, t.speed_cms
                    );
                }
            }
            let _ = write!(w, "]}}");
            let json_bytes = &w.buf[..w.len];

            let mut hdr_buf = [0u8; 160];
            let mut hw = BufWriter::new(&mut hdr_buf);
            let _ = write!(
                hw,
                "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
                json_bytes.len()
            );
            write_all(&mut socket, &hw.buf[..hw.len]).await;
            write_all(&mut socket, json_bytes).await;
        } else {
            let mut hdr_buf = [0u8; 160];
            let mut hw = BufWriter::new(&mut hdr_buf);
            let _ = write!(
                hw,
                "HTTP/1.1 200 OK\r\nContent-Type: text/html; charset=utf-8\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
                HTML_PAGE.len()
            );
            write_all(&mut socket, &hw.buf[..hw.len]).await;
            write_all(&mut socket, HTML_PAGE.as_bytes()).await;
        }

        let _ = socket.flush().await;
        socket.close();
    }
}
