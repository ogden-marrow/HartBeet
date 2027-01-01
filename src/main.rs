#![no_std]
#![no_main]

mod ld2450;

use core::fmt::Write as _;
use portable_atomic::{AtomicU32, Ordering};
use cyw43::JoinOptions;
use cyw43_pio::{DEFAULT_CLOCK_DIVIDER, PioSpi};
use embassy_executor::Spawner;
use embassy_futures::select::{Either, select};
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
use embassy_time::{Duration, Instant, Timer, with_timeout};
use embassy_usb::class::cdc_acm::{CdcAcmClass, Receiver, Sender, State as CdcState};
use embassy_usb::{Builder, Config as UsbConfig, UsbDevice};
use embedded_io_async::Read as _;
use ld2450::{FrameSync, MAX_TARGETS, RadarFrame, Target, Tracker};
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
const HTTP_WORKERS: usize = 4;
const MAX_KEEP_ALIVE_REQS: u8 = 24;
const MDNS_IP: Ipv4Address = Ipv4Address::new(224, 0, 0, 251);
const MDNS_NAME: &[u8] = b"\x09heartbeat\x05local\x00";

static LOG_CH: Channel<CriticalSectionRawMutex, &'static str, 16> = Channel::new();
static IP_U32: AtomicU32 = AtomicU32::new(0);
static HTTP_REQ_COUNT: AtomicU32 = AtomicU32::new(0);

static RADAR_STATE: Mutex<CriticalSectionRawMutex, RadarFrame> = Mutex::new(RadarFrame {
    targets: [Target {
        active: false,
        x_mm: 0,
        y_mm: 0,
        speed_cms: 0,
    }; MAX_TARGETS],
    frame_count: 0,
    byte_count: 0,
    uart_errors: 0,
    rejected_count: 0,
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

async fn write_usb_chunks(sender: &mut Sender<'static, UsbDriver<'static, USB>>, data: &[u8]) {
    for chunk in data.chunks(64) {
        if with_timeout(Duration::from_millis(200), sender.write_packet(chunk))
            .await
            .is_err()
        {
            break;
        }
    }
}

#[embassy_executor::task]
async fn usb_tx_task(mut sender: Sender<'static, UsbDriver<'static, USB>>) -> ! {
    let mut line_buf = [0u8; 128];
    loop {
        match select(LOG_CH.receive(), Timer::after(Duration::from_secs(1))).await {
            Either::First(msg) => {
                if sender.dtr() {
                    write_usb_chunks(&mut sender, msg.as_bytes()).await;
                }
            }
            Either::Second(()) => {
                if sender.dtr() {
                    let s = *RADAR_STATE.lock().await;
                    let ip = IP_U32.load(Ordering::Relaxed).to_be_bytes();
                    let reqs = HTTP_REQ_COUNT.load(Ordering::Relaxed);
                    let mut w = BufWriter::new(&mut line_buf);
                    let _ = write!(
                        w,
                        "STATUS ip={}.{}.{}.{} f={} b={} e={} rej={} req={}\r\n",
                        ip[0], ip[1], ip[2], ip[3],
                        s.frame_count, s.byte_count, s.uart_errors, s.rejected_count, reqs
                    );
                    write_usb_chunks(&mut sender, w.as_bytes()).await;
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
    pkt.windows(MDNS_NAME.len())
        .any(|w| w.eq_ignore_ascii_case(MDNS_NAME))
}

fn build_mdns_response(ip: [u8; 4]) -> [u8; 43] {
    let mut resp = [0u8; 43];
    // Header: ID=0, Flags=0x8400 (Response, Authoritative), QDCOUNT=0, ANCOUNT=1
    resp[2] = 0x84;
    resp[7] = 0x01;
    // Name: \x09heartbeat\x05local\x00 (17 bytes, offset 12..29)
    resp[12..29].copy_from_slice(MDNS_NAME);
    // Type A (1), Class IN + cache-flush (0x8001), TTL=120s, RDLENGTH=4
    resp[29..39].copy_from_slice(&[0x00, 0x01, 0x80, 0x01, 0x00, 0x00, 0x00, 120, 0x00, 0x04]);
    resp[39..43].copy_from_slice(&ip);
    resp
}

#[embassy_executor::task]
async fn mdns_task(stack: Stack<'static>) -> ! {
    let _ = stack.join_multicast_group(IpAddress::Ipv4(MDNS_IP));

    let mut rx_meta = [PacketMetadata::EMPTY; 4];
    let mut rx_buf = [0u8; 512];
    let mut tx_meta = [PacketMetadata::EMPTY; 2];
    let mut tx_buf = [0u8; 128];
    let mut socket = UdpSocket::new(stack, &mut rx_meta, &mut rx_buf, &mut tx_meta, &mut tx_buf);
    if socket.bind(5353).is_err() {
        loop {
            Timer::after(Duration::from_secs(60)).await;
        }
    }

    let mcast_dest = (IpAddress::Ipv4(MDNS_IP), 5353);
    // Initial announcement on startup
    let ip = IP_U32.load(Ordering::Relaxed).to_be_bytes();
    if ip != [0, 0, 0, 0] {
        let _ = socket.send_to(&build_mdns_response(ip), mcast_dest).await;
    }

    let mut pkt = [0u8; 512];
    loop {
        match select(
            socket.recv_from(&mut pkt),
            Timer::after(Duration::from_secs(60)),
        )
        .await
        {
            Either::First(Ok((n, from))) => {
                if n > 12 && (pkt[2] & 0x80) == 0 && contains_heartbeat_local(&pkt[..n]) {
                    let ip = IP_U32.load(Ordering::Relaxed).to_be_bytes();
                    if ip != [0, 0, 0, 0] {
                        let resp = build_mdns_response(ip);
                        let _ = socket.send_to(&resp, mcast_dest).await;
                        if from.endpoint.port != 5353 {
                            let _ = socket.send_to(&resp, from.endpoint).await;
                        }
                    }
                }
            }
            Either::First(Err(_)) => {
                Timer::after(Duration::from_millis(200)).await;
            }
            Either::Second(()) => {
                // Periodic re-announcement so newly joined devices cache heartbeat.local.
                let ip = IP_U32.load(Ordering::Relaxed).to_be_bytes();
                if ip != [0, 0, 0, 0] {
                    let _ = socket.send_to(&build_mdns_response(ip), mcast_dest).await;
                }
            }
        }
    }
}

#[embassy_executor::task]
async fn uart_task(mut rx: BufferedUartRx) -> ! {
    let mut sync = FrameSync::new();
    let mut tracker = Tracker::new();
    let mut buf = [0u8; 64];
    let mut last_bytes = [0u8; 8];
    let mut pending_bytes = 0u32;

    loop {
        match rx.read(&mut buf).await {
            Ok(n) => {
                pending_bytes = pending_bytes.wrapping_add(n as u32);
                let mut frame_updated = false;
                let mut latest_targets = [Target::default(); MAX_TARGETS];
                let mut latest_rejected = 0u32;

                for &b in &buf[..n] {
                    last_bytes.rotate_left(1);
                    last_bytes[7] = b;
                    if let Some((raw_targets, rejected)) = sync.push(b) {
                        latest_targets = tracker.update(&raw_targets);
                        latest_rejected = latest_rejected.wrapping_add(rejected);
                        frame_updated = true;
                    }
                }

                // Only lock shared state when a frame completed or enough raw bytes arrived.
                if frame_updated || pending_bytes >= 128 {
                    let mut state = RADAR_STATE.lock().await;
                    state.byte_count = state.byte_count.wrapping_add(pending_bytes);
                    state.last_bytes = last_bytes;
                    pending_bytes = 0;
                    if frame_updated {
                        state.targets = latest_targets;
                        state.frame_count = state.frame_count.wrapping_add(1);
                        state.rejected_count = state.rejected_count.wrapping_add(latest_rejected);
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

    fn as_bytes(&self) -> &[u8] {
        &self.buf[..self.len]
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

async fn write_all(socket: &mut TcpSocket<'_>, mut data: &[u8]) -> bool {
    while !data.is_empty() {
        match with_timeout(Duration::from_secs(3), socket.write(data)).await {
            Ok(Ok(0)) | Ok(Err(_)) | Err(_) => return false,
            Ok(Ok(n)) => data = &data[n..],
        }
    }
    true
}

async fn read_http_headers(socket: &mut TcpSocket<'_>, buf: &mut [u8]) -> Option<usize> {
    let mut total = 0;
    loop {
        if total == buf.len() {
            return Some(total);
        }
        let n = match with_timeout(Duration::from_millis(1500), socket.read(&mut buf[total..])).await {
            Ok(Ok(0)) | Ok(Err(_)) | Err(_) => return None,
            Ok(Ok(n)) => n,
        };
        total += n;
        if buf[..total].windows(4).any(|w| w == b"\r\n\r\n") {
            return Some(total);
        }
    }
}

fn wants_close(req: &str) -> bool {
    req.lines().any(|line| {
        let lower_eq = line.len() >= 17 && line[..11].eq_ignore_ascii_case("connection:");
        lower_eq && line[11..].trim().eq_ignore_ascii_case("close")
    })
}

fn parse_path(req: &str) -> &str {
    let first_line = req.lines().next().unwrap_or("");
    let mut parts = first_line.split_whitespace();
    let _method = parts.next().unwrap_or("");
    let target = parts.next().unwrap_or("/");
    target.split('?').next().unwrap_or("/")
}

#[embassy_executor::task(pool_size = HTTP_WORKERS)]
async fn http_worker(stack: Stack<'static>, worker_id: usize) -> ! {
    let mut rx_buf = [0u8; 512];
    let mut tx_buf = [0u8; 1536];
    let mut req_buf = [0u8; 512];
    let mut body_buf = [0u8; 256];
    let mut hdr_buf = [0u8; 192];

    loop {
        let mut socket = TcpSocket::new(stack, &mut rx_buf, &mut tx_buf);
        socket.set_nagle_enabled(false);
        socket.set_timeout(Some(Duration::from_secs(3)));
        socket.set_keep_alive(Some(Duration::from_secs(5)));

        if socket.accept(80).await.is_err() {
            Timer::after(Duration::from_millis(10)).await;
            continue;
        }

        let mut clean_close = true;
        for req_idx in 0..MAX_KEEP_ALIVE_REQS {
            let n = match read_http_headers(&mut socket, &mut req_buf).await {
                Some(n) => n,
                None => {
                    clean_close = req_idx > 0;
                    break;
                }
            };

            let req = core::str::from_utf8(&req_buf[..n]).unwrap_or("");
            let path = parse_path(req);
            let close = wants_close(req) || req_idx + 1 == MAX_KEEP_ALIVE_REQS;
            let conn_hdr = if close { "close" } else { "keep-alive" };
            HTTP_REQ_COUNT.fetch_add(1, Ordering::Relaxed);

            let ok = match path {
                "/api/bootsel" => {
                    let body = b"Rebooting to BOOTSEL...\n";
                    let mut hw = BufWriter::new(&mut hdr_buf);
                    let _ = write!(
                        hw,
                        "HTTP/1.1 200 OK\r\nContent-Type: text/plain\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
                        body.len()
                    );
                    let sent = write_all(&mut socket, hw.as_bytes()).await
                        && write_all(&mut socket, body).await;
                    let _ = with_timeout(Duration::from_secs(1), socket.flush()).await;
                    socket.close();
                    Timer::after(Duration::from_millis(150)).await;
                    reset_to_usb_boot(0, 0);
                    sent
                }
                "/favicon.ico" => {
                    let mut hw = BufWriter::new(&mut hdr_buf);
                    let _ = write!(
                        hw,
                        "HTTP/1.1 204 No Content\r\nCache-Control: max-age=86400\r\nConnection: {}\r\n\r\n",
                        conn_hdr
                    );
                    write_all(&mut socket, hw.as_bytes()).await
                }
                "/api/targets" => {
                    let s = *RADAR_STATE.lock().await;
                    let mut w = BufWriter::new(&mut body_buf);
                    let _ = write!(
                        w,
                        "{{\"frames\":{},\"rejected\":{},\"targets\":[",
                        s.frame_count, s.rejected_count
                    );
                    let mut first = true;
                    for t in s.targets {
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

                    let mut hw = BufWriter::new(&mut hdr_buf);
                    let _ = write!(
                        hw,
                        "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nCache-Control: no-store\r\nContent-Length: {}\r\nConnection: {}\r\n\r\n",
                        w.len, conn_hdr
                    );
                    write_all(&mut socket, hw.as_bytes()).await
                        && write_all(&mut socket, w.as_bytes()).await
                }
                "/api/debug" => {
                    let s = *RADAR_STATE.lock().await;
                    let ip = IP_U32.load(Ordering::Relaxed).to_be_bytes();
                    let uptime_s = Instant::now().as_secs();
                    let reqs = HTTP_REQ_COUNT.load(Ordering::Relaxed);
                    let mut w = BufWriter::new(&mut body_buf);
                    let _ = write!(
                        w,
                        "{{\"ip\":\"{}.{}.{}.{}\",\"uptime_s\":{},\"worker\":{},\"reqs\":{},\"frames\":{},\"bytes\":{},\"errors\":{},\"rejected\":{},\"last\":\"{:02x}{:02x}{:02x}{:02x}{:02x}{:02x}{:02x}{:02x}\"}}",
                        ip[0], ip[1], ip[2], ip[3],
                        uptime_s, worker_id, reqs,
                        s.frame_count, s.byte_count, s.uart_errors, s.rejected_count,
                        s.last_bytes[0], s.last_bytes[1], s.last_bytes[2], s.last_bytes[3],
                        s.last_bytes[4], s.last_bytes[5], s.last_bytes[6], s.last_bytes[7],
                    );

                    let mut hw = BufWriter::new(&mut hdr_buf);
                    let _ = write!(
                        hw,
                        "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nCache-Control: no-store\r\nContent-Length: {}\r\nConnection: {}\r\n\r\n",
                        w.len, conn_hdr
                    );
                    write_all(&mut socket, hw.as_bytes()).await
                        && write_all(&mut socket, w.as_bytes()).await
                }
                _ => {
                    let mut hw = BufWriter::new(&mut hdr_buf);
                    let _ = write!(
                        hw,
                        "HTTP/1.1 200 OK\r\nContent-Type: text/html; charset=utf-8\r\nCache-Control: no-cache\r\nContent-Length: {}\r\nConnection: {}\r\n\r\n",
                        HTML_PAGE.len(), conn_hdr
                    );
                    write_all(&mut socket, hw.as_bytes()).await
                        && write_all(&mut socket, HTML_PAGE.as_bytes()).await
                }
            };

            if !ok {
                clean_close = false;
                break;
            }
            if with_timeout(Duration::from_secs(2), socket.flush()).await.is_err() {
                clean_close = false;
                break;
            }
            if close {
                break;
            }
        }

        if clean_close {
            socket.close();
            let _ = with_timeout(Duration::from_millis(500), socket.flush()).await;
        } else {
            socket.abort();
        }
    }
}

async fn connect_wifi_and_dhcp(control: &mut cyw43::Control<'_>, stack: Stack<'static>) {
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

    if let Some(cfg) = stack.config_v4() {
        let octets = cfg.address.address().octets();
        IP_U32.store(u32::from_be_bytes(octets), Ordering::Relaxed);
    }
    control.gpio_set(0, true).await;
    log_msg("HTTP_READY\r\n");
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

    Timer::after(Duration::from_millis(300)).await;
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
    spawner.spawn(uart_task(rx).unwrap());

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

    static STATE: StaticCell<cyw43::State> = StaticCell::new();
    let state = STATE.init(cyw43::State::new());
    let (net_device, mut control, runner) = cyw43::new(state, pwr, spi, &FW, nvram).await;
    spawner.spawn(cyw43_task(runner).unwrap());

    control.init(cyw43_firmware::CYW43_43439A0_CLM).await;
    control
        .set_power_management(cyw43::PowerManagementMode::None)
        .await;

    // Network stack with room for DHCP + mDNS + 4 HTTP workers + spare sockets
    static RESOURCES: StaticCell<StackResources<10>> = StaticCell::new();
    let seed = rng.next_u64();
    let (stack, runner) = embassy_net::new(
        net_device,
        Config::dhcpv4(Default::default()),
        RESOURCES.init(StackResources::new()),
        seed,
    );
    spawner.spawn(net_task(runner).unwrap());

    connect_wifi_and_dhcp(&mut control, stack).await;

    spawner.spawn(mdns_task(stack).unwrap());
    for worker_id in 0..HTTP_WORKERS {
        spawner.spawn(http_worker(stack, worker_id).unwrap());
    }

    // Lightweight Wi-Fi / DHCP watchdog: auto-reconnects if link drops.
    let mut down_ticks: u8 = 0;
    loop {
        Timer::after(Duration::from_secs(2)).await;
        if let Some(cfg) = stack.config_v4() {
            let ip = u32::from_be_bytes(cfg.address.address().octets());
            IP_U32.store(ip, Ordering::Relaxed);
        }
        if stack.is_link_up() && stack.is_config_up() {
            down_ticks = 0;
            control.gpio_set(0, true).await;
        } else {
            down_ticks = down_ticks.saturating_add(1);
            control.gpio_set(0, down_ticks % 2 == 0).await;
            if down_ticks >= 3 {
                down_ticks = 0;
                connect_wifi_and_dhcp(&mut control, stack).await;
            }
        }
    }
}
