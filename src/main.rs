#![no_std]
#![no_main]

use core::cell::RefCell;

use arbitrary_int::{u24, u31};
use defmt::{info, panic, unwrap};
use embassy_nrf::{
    bind_interrupts,
    gpio::{
        self,
        Level::{High, Low},
        OutputDrive::Standard,
        Pull,
    },
    interrupt, pac, peripherals, pwm, qspi, rtc, saadc, spim, twim, uarte,
    usb::{self, vbus_detect::HardwareVbusDetect},
};
use embassy_sync::blocking_mutex::{Mutex, raw::CriticalSectionRawMutex};
use embassy_time::Timer;
use embassy_usb::{
    UsbDevice,
    class::cdc_acm::{self, CdcAcmClass},
    driver::EndpointError,
};
use portable_atomic::AtomicU64;
use static_cell::{ConstStaticCell, StaticCell};

bind_interrupts!(struct Irqs {
    UARTE0 => uarte::InterruptHandler<peripherals::UARTE0>;
    UARTE1 => uarte::InterruptHandler<peripherals::UARTE1>;
    SPI2 => spim::InterruptHandler<peripherals::SPI2>;
    TWISPI0 => twim::InterruptHandler<peripherals::TWISPI0>;
    SAADC => saadc::InterruptHandler;
    QSPI => qspi::InterruptHandler<peripherals::QSPI>;
    USBD => usb::InterruptHandler<peripherals::USBD>;
    CLOCK_POWER => usb::vbus_detect::InterruptHandler;
});

static RTC_OVERFLOWS: AtomicU64 = AtomicU64::new(0);
static RTC: Mutex<CriticalSectionRawMutex, RefCell<Option<rtc::Rtc<'static>>>> =
    Mutex::new(RefCell::new(None));

#[embassy_executor::main]
async fn main(spawner: embassy_executor::Spawner) {
    let p = {
        let mut config = embassy_nrf::config::Config::default();
        // P0/P1/P4 reserved for softdevice
        config.gpiote_interrupt_priority = interrupt::Priority::P2;
        config.time_interrupt_priority = interrupt::Priority::P2;
        embassy_nrf::init(config)
    };

    #[cfg(debug_assertions)]
    {
        let mut rtc = unwrap!(rtc::Rtc::new(p.RTC2, 2));
        rtc.enable_interrupt(rtc::Interrupt::Overflow, true);
        rtc.enable_event(embassy_nrf::rtc::Interrupt::Overflow);
        rtc.enable();
        RTC.lock(|r| {
            *r.borrow_mut() = Some(rtc);
        });
    }

    let charger_detect = gpio::Input::new(p.P0_05, Pull::None);
    let _charger_done = gpio::Input::new(p.P1_04, Pull::None);
    let _charger_charge = gpio::Input::new(p.P1_03, Pull::None);

    if charger_detect.is_high() {
        pac::CLOCK.tasks_hfclkstart().write_value(1);
        while pac::CLOCK.events_hfclkstarted().read() != 1 {}

        let driver = usb::Driver::new(p.USBD, Irqs, HardwareVbusDetect::new(Irqs));

        let mut config = embassy_usb::Config::new(0xc0de, 0xcafe);
        config.manufacturer = Some("Experimental");
        config.product = Some("T1000-E Example");
        config.serial_number = Some("12345678");
        config.max_power = 200;
        config.max_packet_size_0 = 64;

        static CONFIG_DESC: ConstStaticCell<[u8; 256]> = ConstStaticCell::new([0; 256]);
        static BOS_DESC: ConstStaticCell<[u8; 256]> = ConstStaticCell::new([0; 256]);
        static MSOS_DESC: ConstStaticCell<[u8; 128]> = ConstStaticCell::new([0; 128]);
        static CONTROL_BUF: ConstStaticCell<[u8; 128]> = ConstStaticCell::new([0; 128]);
        let mut builder = embassy_usb::Builder::new(
            driver,
            config,
            CONFIG_DESC.take(),
            BOS_DESC.take(),
            MSOS_DESC.take(),
            CONTROL_BUF.take(),
        );

        static STATE: StaticCell<cdc_acm::State> = StaticCell::new();
        // let serial = CdcAcmClass::new(&mut builder, STATE.init(cdc_acm::State::new()), 64);
        let trace = CdcAcmClass::new(&mut builder, STATE.init(cdc_acm::State::new()), 64);
        let usb = builder.build();

        unwrap!(spawner.spawn(usb_task(usb)));
        // unwrap!(spawner.spawn(echo_task(serial)));
        unwrap!(spawner.spawn(defmt_forward_task(trace)));
    }

    let mut led_green = gpio::Output::new(p.P0_24, Low, Standard);
    let mut _led_red = gpio::Output::new(p.P0_03, Low, Standard); // NC?
    let button = gpio::Input::new(p.P0_06, Pull::Down);

    #[cfg(debug_assertions)]
    let mut _debug = {
        let mut config = uarte::Config::default();
        config.baudrate = uarte::Baudrate::BAUD115200;
        uarte::Uarte::new(p.UARTE0, p.P0_17, p.P0_16, Irqs, config)
    };

    let mut _sense = {
        let _en = gpio::Output::new(p.P1_06, Low, Standard);
        let config = saadc::Config::default();
        let channel_config = [
            // p.P0_05 AIN3 CHARGER DETECT
            saadc::ChannelConfig::single_ended(p.P0_04), // AIN1 VCC
            saadc::ChannelConfig::single_ended(p.P0_31), // AIN7 NTC
            saadc::ChannelConfig::single_ended(p.P0_29), // AIN5 PHOTO
            saadc::ChannelConfig::single_ended(p.P0_02), // AIN0 BAT
        ];
        saadc::Saadc::new(p.SAADC, Irqs, config, channel_config)
    };

    let _buzzer = {
        let _en = gpio::Output::new(p.P1_05, Low, Standard);
        let pwm = pwm::SimplePwm::new_1ch(p.PWM1, p.P0_25);
        pwm.set_prescaler(pwm::Prescaler::Div128);
        pwm.set_max_duty(32767);
        pwm
    };

    let _acc = {
        let config = twim::Config::default();
        static RAM_BUFFER: ConstStaticCell<[u8; 16]> = ConstStaticCell::new([0; 16]);
        let i2c = twim::Twim::new(p.TWISPI0, Irqs, p.P0_26, p.P0_27, config, RAM_BUFFER.take());
        let _en = gpio::Output::new(p.P1_07, Low, Standard);
        let _int1 = gpio::Input::new(p.P1_02, Pull::None);
        i2c
        // qma6100p
    };

    let _gnss = {
        let _en = gpio::Output::new(p.P1_11, Low, Standard);
        let _vrtc_en = gpio::Output::new(p.P0_08, Low, Standard);
        let _reset = gpio::Output::new(p.P1_15, Low, Standard);
        let _nreset_out = gpio::Input::new(p.P1_14, Pull::Up);
        let _sleep_int = gpio::Output::new(p.P1_12, Low, Standard);
        let _rtc_int = gpio::Output::new(p.P0_15, Low, Standard);
        let mut config = uarte::Config::default();
        config.baudrate = uarte::Baudrate::BAUD115200;
        uarte::Uarte::new(p.UARTE1, p.P0_14, p.P0_13, Irqs, config)
        // ag3335
    };

    let _flash = {
        let _en = gpio::Output::new(p.P1_13, Low, Standard);
        let mut config = qspi::Config::default();
        config.capacity = 8 << 20;
        config.frequency = qspi::Frequency::M32;
        config.read_opcode = qspi::ReadOpcode::READ4IO;
        config.write_opcode = qspi::WriteOpcode::PP4IO;
        config.write_page_size = qspi::WritePageSize::_256BYTES;
        qspi::Qspi::new(
            p.QSPI, Irqs, p.P0_19, p.P0_20, p.P0_21, p.P0_22, p.P0_23, p.P1_00, config,
        )
        // GD25Q64EN (or P25Q16H ?)
    };

    let mut radio = {
        let mut config = spim::Config::default();
        config.frequency = spim::Frequency::M16;
        let spim = spim::Spim::new(p.SPI2, Irqs, p.P0_11, p.P1_08, p.P1_09, config);
        let ncs = gpio::Output::new(p.P0_12, High, Standard);
        let spi = unwrap!(embedded_hal_bus::spi::ExclusiveDevice::new(
            spim,
            ncs,
            embedded_hal_bus::spi::NoDelay
        ));
        let busy = gpio::Input::new(p.P0_07, Pull::None);
        let _dio9 = gpio::Input::new(p.P1_01, Pull::Down); // irq
        let mut nreset = gpio::Output::new(p.P1_10, Low, Standard);
        Timer::after_millis(1).await;
        nreset.set_high();
        let mut radio = unwrap!(lr11xx::Lr11xx::new(spi, busy).await);
        unwrap!(radio.set_reg_mode(true).await);

        let en = lr11xx::ops::RfSwitch::default()
            .with_rfsw0(true)
            .with_rfsw1(true)
            .with_rfsw2(true)
            .with_rfsw3(true);
        let rx = lr11xx::ops::RfSwitch::default()
            .with_rfsw0(true)
            .with_rfsw3(true);
        let tx = lr11xx::ops::RfSwitch::default()
            .with_rfsw0(true)
            .with_rfsw1(true)
            .with_rfsw3(true);
        let tx_hp = lr11xx::ops::RfSwitch::default()
            .with_rfsw1(true)
            .with_rfsw3(true);
        let gnss = lr11xx::ops::RfSwitch::default().with_rfsw1(true);
        let cfg = lr11xx::ops::RfSwitchConfig::builder()
            .with_enable(en)
            .with_standby(Default::default())
            .with_rx(rx)
            .with_tx(tx)
            .with_tx_hp(tx_hp)
            .with_gnss(gnss)
            .with_wifi(Default::default())
            .build();
        unwrap!(radio.set_dio_as_rf_switch(cfg).await);

        let cfg = lr11xx::ops::LfClkConfig::builder()
            .with_sel(lr11xx::ops::LfClkSel::Crystal)
            .with_wait(true)
            .build();
        unwrap!(radio.config_lf_clock(cfg).await);

        let cfg = lr11xx::ops::TcxoMode::builder()
            .with_delay(u24::new(164))
            .with_tune(lr11xx::ops::TcxoTune::V3p0)
            .build();
        unwrap!(radio.set_tcxo_mode(cfg).await);

        unwrap!(radio.clear_errors().await);

        let cfg = lr11xx::ops::Calibrate::builder()
            .with_lf_rc(true)
            .with_hf_rc(true)
            .with_pll(true)
            .with_adc(true)
            .with_img(true)
            .with_pll_tx(true)
            .build();
        unwrap!(radio.calibrate(cfg).await);

        unwrap!(radio.set_packet_type(lr11xx::ops::PacketType::Gfsk).await);
        unwrap!(radio.set_rf_frequency(868_000_000).await);
        unwrap!(radio.calib_image(lr11xx::ops::Band::Ism863_870).await);

        let cfg = lr11xx::ops::GfskModulation::builder()
            .with_fdev(0)
            .with_bandwidth(lr11xx::ops::GfskBandwidth::Hz234300)
            .with_shape(lr11xx::ops::GfskShape::None)
            .with_bitrate(u31::new(0))
            .with_fractional(false)
            .build();
        unwrap!(radio.set_gfsk_modulation(cfg).await);

        let cfg = lr11xx::ops::GfskPacket::builder()
            .with_preamble_length_tx(0)
            .with_preamble_detect(0)
            .with_sync_word_len(0)
            .with_addr_filter(lr11xx::ops::AddressFilter::None)
            .with_packet_type(lr11xx::ops::GfskPacketType::Known)
            .with_payload_len(0)
            .with_crc_type(lr11xx::ops::CrcType::Off)
            .with_whitening(false)
            .build();
        unwrap!(radio.set_gfsk_packet(cfg).await);

        // Configure the chip to be controlled manually
        unwrap!(
            radio
                .write_regmem_mask32(0x00F20214, 0x00080000, 0x00080000)
                .await
        );
        unwrap!(
            radio
                .write_regmem_mask32(0x00F20230, 0x71110000, 0x71100000)
                .await
        );

        let freq = 868_000_000;
        let cfg = if freq <= 600_000_000 {
            lr11xx::ops::RssiCalibration::builder()
                .with_gain_offset(0)
                .with_g4(lr11xx::ops::RssiGain::P2dB0)
                .with_g5(lr11xx::ops::RssiGain::P2dB0)
                .with_g6(lr11xx::ops::RssiGain::P0dB5)
                .with_g7(lr11xx::ops::RssiGain::P1dB5)
                .with_g8(lr11xx::ops::RssiGain::Zero)
                .with_g9(lr11xx::ops::RssiGain::N1dB0)
                .with_g10(lr11xx::ops::RssiGain::N2dB0)
                .with_g11(lr11xx::ops::RssiGain::N2dB0)
                .with_g12(lr11xx::ops::RssiGain::P3dB0)
                .with_g13(lr11xx::ops::RssiGain::P3dB0)
                .with_g13hp1(lr11xx::ops::RssiGain::P3dB0)
                .with_g13hp2(lr11xx::ops::RssiGain::P3dB0)
                .with_g13hp3(lr11xx::ops::RssiGain::P3dB0)
                .with_g13hp4(lr11xx::ops::RssiGain::P3dB0)
                .with_g13hp5(lr11xx::ops::RssiGain::P1dB5)
                .with_g13hp6(lr11xx::ops::RssiGain::P3dB0)
                .with_g13hp7(lr11xx::ops::RssiGain::P3dB0)
                .build()
        } else if freq <= 2_000_000_000 {
            lr11xx::ops::RssiCalibration::builder()
                .with_gain_offset(2018)
                .with_g4(lr11xx::ops::RssiGain::N1dB0)
                .with_g5(lr11xx::ops::RssiGain::N2dB0)
                .with_g6(lr11xx::ops::RssiGain::P1dB5)
                .with_g7(lr11xx::ops::RssiGain::P2dB0)
                .with_g8(lr11xx::ops::RssiGain::P3dB0)
                .with_g9(lr11xx::ops::RssiGain::P2dB0)
                .with_g10(lr11xx::ops::RssiGain::P3dB0)
                .with_g11(lr11xx::ops::RssiGain::P3dB5)
                .with_g12(lr11xx::ops::RssiGain::N4dB0)
                .with_g13(lr11xx::ops::RssiGain::N3dB5)
                .with_g13hp1(lr11xx::ops::RssiGain::N2dB0)
                .with_g13hp2(lr11xx::ops::RssiGain::N4dB0)
                .with_g13hp3(lr11xx::ops::RssiGain::N2dB0)
                .with_g13hp4(lr11xx::ops::RssiGain::N2dB0)
                .with_g13hp5(lr11xx::ops::RssiGain::N1dB0)
                .with_g13hp6(lr11xx::ops::RssiGain::N2dB0)
                .with_g13hp7(lr11xx::ops::RssiGain::N3dB5)
                .build()
        } else {
            lr11xx::ops::RssiCalibration::builder()
                .with_gain_offset(0)
                .with_g4(lr11xx::ops::RssiGain::P2dB5)
                .with_g5(lr11xx::ops::RssiGain::P2dB0)
                .with_g6(lr11xx::ops::RssiGain::P1dB5)
                .with_g7(lr11xx::ops::RssiGain::P2dB0)
                .with_g8(lr11xx::ops::RssiGain::P1dB0)
                .with_g9(lr11xx::ops::RssiGain::P1dB5)
                .with_g10(lr11xx::ops::RssiGain::P1dB0)
                .with_g11(lr11xx::ops::RssiGain::P1dB0)
                .with_g12(lr11xx::ops::RssiGain::N4dB0)
                .with_g13(lr11xx::ops::RssiGain::P3dB5)
                .with_g13hp1(lr11xx::ops::RssiGain::P3dB0)
                .with_g13hp2(lr11xx::ops::RssiGain::P3dB0)
                .with_g13hp3(lr11xx::ops::RssiGain::P2dB5)
                .with_g13hp4(lr11xx::ops::RssiGain::P2dB5)
                .with_g13hp5(lr11xx::ops::RssiGain::P2dB0)
                .with_g13hp6(lr11xx::ops::RssiGain::P3dB0)
                .with_g13hp7(lr11xx::ops::RssiGain::P3dB0)
                .build()
        };
        unwrap!(radio.set_rssi_calibration(cfg).await);

        radio
    };

    let mut old = false;
    loop {
        led_green.set_high();
        Timer::after_millis(200).await;
        led_green.set_low();
        Timer::after_millis(200).await;
        let new = button.is_high();
        if new && !old {
            let _ = radio.status().await;
            info!("status {}", unwrap!(radio.status().await));
            info!("errors {}", unwrap!(radio.errors().await));
            //info!("temp {}", unwrap!(radio.temp().await));
            //info!("vbat {}", unwrap!(radio.vbat().await));
        }
        old = new;
    }

    // embassy_nrf::power::set_system_off();
}

type MyDriver = usb::Driver<'static, HardwareVbusDetect>;

#[embassy_executor::task]
async fn usb_task(mut device: UsbDevice<'static, MyDriver>) {
    device.run().await;
    // device.disable().await;
}

struct Disconnected;

impl From<EndpointError> for Disconnected {
    fn from(val: EndpointError) -> Self {
        match val {
            EndpointError::BufferOverflow => panic!("Buffer overflow"),
            EndpointError::Disabled => Disconnected,
        }
    }
}

#[embassy_executor::task]
async fn echo_task(mut cdc: CdcAcmClass<'static, MyDriver>) {
    loop {
        cdc.wait_connection().await;
        let _ = echo(&mut cdc).await;
    }
}

async fn echo(class: &mut CdcAcmClass<'static, MyDriver>) -> Result<(), Disconnected> {
    let mut buf = [0; 64];
    loop {
        class.write_packet(b"-").await?;
        let n = class.read_packet(&mut buf).await?;
        let data = &buf[..n];
        class.write_packet(data).await?;
    }
}

#[embassy_executor::task]
async fn defmt_forward_task(cdc: CdcAcmClass<'static, MyDriver>) {
    let _ = defmtusb::logger(cdc.split().0, 64).await;
}

#[interrupt]
fn RTC2() {
    RTC.lock(|r| {
        let mut r0 = r.borrow_mut();
        let r = r0.as_mut().unwrap();
        if r.is_event_triggered(rtc::Interrupt::Overflow) {
            RTC_OVERFLOWS.fetch_add(1, core::sync::atomic::Ordering::Relaxed);
            r.reset_event(embassy_nrf::rtc::Interrupt::Overflow);
        }
    });
}

use core::panic::PanicInfo;
use core::sync::atomic::{AtomicBool, Ordering};

#[panic_handler]
fn panic(info: &PanicInfo) -> ! {
    static PANICKED: AtomicBool = AtomicBool::new(false);
    if !PANICKED.load(Ordering::Relaxed) {
        PANICKED.store(true, Ordering::Relaxed);
        // defmt::error!("{}", defmt::Display2Format(info));
    }
    // TODO flush!
    hard_fault();
}

fn hard_fault() -> ! {
    // If `UsageFault` is enabled, we disable that first, since otherwise `udf` will cause that
    // exception instead of `HardFault`.
    {
        const SHCSR: *mut u32 = 0xE000ED24usize as _;
        const USGFAULTENA: usize = 18;

        unsafe {
            let mut shcsr = core::ptr::read_volatile(SHCSR);
            shcsr &= !(1 << USGFAULTENA);
            core::ptr::write_volatile(SHCSR, shcsr);
        }
    }
    cortex_m::asm::udf();
}
