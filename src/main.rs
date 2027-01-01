#![no_std]
#![no_main]

mod ld2450;

use core::fmt::Write as _;
use cyw43::JoinOptions;
use cyw43_pio::{DEFAULT_CLOCK_DIVIDER, PioSpi};
use embassy_executor::Spawner;
use embassy_net::tcp::TcpSocket;
use embassy_net::{Config, StackResources};
use embassy_rp::bind_interrupts;
use embassy_rp::clocks::RoscRng;
use embassy_rp::gpio::{Level, Output};
use embassy_rp::peripherals::{DMA_CH0, DMA_CH1, DMA_CH2, PIO0, UART0};
use embassy_rp::pio::{InterruptHandler as PioInterruptHandler, Pio};
use embassy_rp::uart::{Config as UartConfig, InterruptHandler as UartInterruptHandler, UartRx};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::mutex::Mutex;
use embassy_time::{Duration, Timer};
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

static RADAR_STATE: Mutex<CriticalSectionRawMutex, RadarFrame> = Mutex::new(RadarFrame {
    targets: [ld2450::Target {
        active: false,
        x_mm: 0,
        y_mm: 0,
        speed_cms: 0,
    }; 3],
    frame_count: 0,
});

bind_interrupts!(struct Irqs {
    PIO0_IRQ_0 => PioInterruptHandler<PIO0>;
    UART0_IRQ => UartInterruptHandler<UART0>;
    DMA_IRQ_0 => embassy_rp::dma::InterruptHandler<DMA_CH0>,
                 embassy_rp::dma::InterruptHandler<DMA_CH1>,
                 embassy_rp::dma::InterruptHandler<DMA_CH2>;
});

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

#[embassy_executor::task]
async fn uart_task(mut rx: UartRx<'static, embassy_rp::uart::Async>) -> ! {
    let mut sync = FrameSync::new();
    let mut byte = [0u8; 1];

    loop {
        if rx.read(&mut byte).await.is_ok() {
            if let Some(targets) = sync.push(byte[0]) {
                let mut state = RADAR_STATE.lock().await;
                state.targets = targets;
                state.frame_count = state.frame_count.wrapping_add(1);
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

    // UART0 on GP0 (TX) / GP1 (RX) at 256000 baud for HLK-LD2450
    let mut uart_cfg = UartConfig::default();
    uart_cfg.baudrate = 256_000;
    let uart = embassy_rp::uart::Uart::new(
        p.UART0,
        p.PIN_0,
        p.PIN_1,
        Irqs,
        p.DMA_CH1,
        p.DMA_CH2,
        uart_cfg,
    );
    let (_tx, rx) = uart.split();
    spawner.spawn(uart_task(rx).unwrap());

    // CYW43439 Wi-Fi on Pico WH
    static FW: cyw43::Aligned<cyw43::A4, [u8; 231077]> =
        cyw43::Aligned(*cyw43_firmware::CYW43_43439A0);
    let nvram = cyw43::aligned_bytes!("../firmware/nvram_rp2040.txt");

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
        .set_power_management(cyw43::PowerManagementMode::PowerSave)
        .await;

    // Network stack with DHCP
    static RESOURCES: StaticCell<StackResources<4>> = StaticCell::new();
    let seed = rng.next_u64();
    let (stack, runner) = embassy_net::new(
        net_device,
        Config::dhcpv4(Default::default()),
        RESOURCES.init(StackResources::new()),
        seed,
    );
    spawner.spawn(net_task(runner).unwrap());

    // Join Wi-Fi
    loop {
        match control
            .join(WIFI_SSID, JoinOptions::new(WIFI_PASSWORD.as_bytes()))
            .await
        {
            Ok(_) => break,
            Err(_) => Timer::after(Duration::from_millis(1000)).await,
        }
    }

    stack.wait_config_up().await;
    // Turn onboard LED solid ON once Wi-Fi + DHCP are up
    control.gpio_set(0, true).await;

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
        if req.starts_with("GET /api/targets") {
            let snapshot = *RADAR_STATE.lock().await;
            let mut w = BufWriter::new(&mut json_buf);
            let _ = write!(w, "{{\"frames\":{},\"targets\":[", snapshot.frame_count);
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
