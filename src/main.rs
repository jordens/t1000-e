#![no_std]
#![no_main]

use core::cell::RefCell;

use arbitrary_int::{Number, u4, u24};
use assign_resources::assign_resources;
use defmt::{assert_eq, expect, info, panic, unwrap};
use embassy_futures::select::{Either, select};
use embassy_nrf::{
    Peri, bind_interrupts, buffered_uarte,
    gpio::{
        self,
        Level::{High, Low},
        OutputDrive::Standard,
        Pull,
    },
    interrupt, pac, peripherals, pwm, qspi, rtc, saadc, spim, twim, uarte,
    usb::{self, vbus_detect::HardwareVbusDetect},
};
use embassy_sync::{
    blocking_mutex::{
        Mutex,
        raw::{CriticalSectionRawMutex, ThreadModeRawMutex},
    },
    channel::Channel,
};
use embassy_time::{Duration, Timer};
use embassy_usb::{
    UsbDevice,
    class::cdc_acm::{self, CdcAcmClass},
    driver::EndpointError,
};
use portable_atomic::AtomicU64;
use qma6100p::Qma6100p;
use static_cell::{ConstStaticCell, StaticCell};

mod debounce;
use debounce::{Classify, Debounce, Press};

assign_resources! {
    charger: Charger {
        detect: P0_05,
        done: P1_04,
        charge: P1_03,
    }
    gpio: Gpio {
        led: P0_24,
        // led_red: P0_03, // NC
        button: P0_06,
        buzzer_en: P1_05,
        pwm: PWM1,
        pwm_pin: P0_25,
    }
    sense: Sense {
        en: P1_06,
        adc: SAADC,
        battery: P0_02, // AIN0
        vcc: P0_04,
        ntc: P0_31, // AIN7
        lux: P0_29, // AIN5,
    }
    acc: Acc {
        twi: TWISPI0,
        en: P1_07,
        sda: P0_26,
        scl: P0_27,
        int: P1_02,
    }
    gnss: Gnss {
        en: P1_11,
        reset: P1_15,
        vrtc_en: P0_08,
        sleep_int: P1_12,
        rtc_int: P0_15,
        resetb_out: P1_14,
        rx: P0_14,
        tx: P0_13,
        uart: UARTE1,
        timer: TIMER0,
        ppi0: PPI_CH0,
        ppi1: PPI_CH1,
        ppig: PPI_GROUP0,
    }
    debug: Debug {
        uart: UARTE0,
        rx: P0_17,
        tx: P0_16,
    }
    radio: Radio {
        nreset: P1_10,
        int: P1_01,
        busy: P0_07,
        sck: P0_11,
        miso: P1_08,
        mosi: P1_09,
        nss: P0_12,
        spi: SPI2,
    }
    flash: Flash {
        en: P1_13,
        qspi: QSPI,
        sck: P0_19,
        csn: P0_20,
        io0: P0_21,
        io1: P0_22,
        io2: P0_23,
        io3: P1_00,
    }
}

bind_interrupts!(struct Irq {
    UARTE0 => uarte::InterruptHandler<peripherals::UARTE0>;
    UARTE1 => buffered_uarte::InterruptHandler<peripherals::UARTE1>;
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
        config.debug = embassy_nrf::config::Debug::Disallowed;
        embassy_nrf::init(config)
    };

    let r = split_resources!(p);

    {
        let mut rtc = unwrap!(rtc::Rtc::new(p.RTC2, 2));
        rtc.enable_interrupt(rtc::Interrupt::Overflow, true);
        rtc.enable_event(embassy_nrf::rtc::Interrupt::Overflow);
        rtc.enable();
        RTC.lock(|r| r.borrow_mut().replace(rtc));
    }

    let charger_detect = {
        let r = r.charger;
        let detect = gpio::Input::new(r.detect, Pull::None);
        let d = detect.is_high();
        detect.persist();
        let done = gpio::Input::new(r.done, Pull::None);
        done.persist();
        let charge = gpio::Input::new(r.charge, Pull::None);
        charge.persist();
        d
    };

    if charger_detect {
        pac::CLOCK.tasks_hfclkstart().write_value(1);
        while pac::CLOCK.events_hfclkstarted().read() != 1 {}

        let driver = usb::Driver::new(p.USBD, Irq, HardwareVbusDetect::new(Irq));

        let mut config = embassy_usb::Config::new(0xc0de, 0xcafe);
        config.manufacturer = Some("Experimental");
        config.product = Some("Rust T1000-E");
        // config.serial_number = Some("12345678");
        config.max_power = 200;
        config.max_packet_size_0 = 64;

        static CONFIG_DESC: ConstStaticCell<[u8; 256]> = ConstStaticCell::new([0; _]);
        static BOS_DESC: ConstStaticCell<[u8; 256]> = ConstStaticCell::new([0; _]);
        static MSOS_DESC: ConstStaticCell<[u8; 128]> = ConstStaticCell::new([0; _]);
        static CONTROL_BUF: ConstStaticCell<[u8; 128]> = ConstStaticCell::new([0; _]);
        let mut builder = embassy_usb::Builder::new(
            driver,
            config,
            CONFIG_DESC.take(),
            BOS_DESC.take(),
            MSOS_DESC.take(),
            CONTROL_BUF.take(),
        );

        static CDCACM_STATE: StaticCell<cdc_acm::State> = StaticCell::new();
        // let serial = CdcAcmClass::new(&mut builder, STATE.init(cdc_acm::State::new()), 64);
        let trace = CdcAcmClass::new(&mut builder, CDCACM_STATE.init(cdc_acm::State::new()), 64);
        // use embassy_usb::class::hid;
        // static HID_STATE: StaticCell<hid::State> = StaticCell::new();
        // gen_hid_descriptor...
        // let config = hid::Config {
        //     report_descriptor: &[],
        //     request_handler: None,
        //     poll_ms: 255,
        //     max_packet_size: 16,
        // };
        // let _hidwrite = hid::HidWriter::<'_, _, 16>::new(
        //     &mut builder,
        //     HID_STATE.init(hid::State::new()),
        //     config,
        // );

        unwrap!(spawner.spawn(usb(builder.build())));
        // unwrap!(spawner.spawn(echo_task(serial)));
        unwrap!(spawner.spawn(defmt_forward_task(trace)));
    }

    let mut _debug = {
        let r = r.debug;
        let mut config = uarte::Config::default();
        config.baudrate = uarte::Baudrate::BAUD115200;
        uarte::Uarte::new(r.uart, r.rx, r.tx, Irq, config)
    };

    let mut _sense = {
        let r = r.sense;
        let en = gpio::Output::new(r.en, Low, Standard);
        en.persist();
        let config = saadc::Config::default();
        let channel_config = [
            // p.P0_05 AIN3 CHARGER DETECT
            saadc::ChannelConfig::single_ended(r.vcc),
            saadc::ChannelConfig::single_ended(r.ntc),
            saadc::ChannelConfig::single_ended(r.lux),
            saadc::ChannelConfig::single_ended(r.battery),
        ];
        saadc::Saadc::new(r.adc, Irq, config, channel_config)
    };

    let mut _flash = {
        let r = r.flash;
        let en = gpio::Output::new(r.en, Low, Standard);
        en.persist();
        let mut config = qspi::Config::default();
        config.capacity = 8 << 20;
        config.frequency = qspi::Frequency::M32;
        config.read_opcode = qspi::ReadOpcode::READ4IO;
        config.write_opcode = qspi::WriteOpcode::PP4IO;
        config.write_page_size = qspi::WritePageSize::_256BYTES;
        qspi::Qspi::new(
            r.qspi, Irq, r.sck, r.csn, r.io0, r.io1, r.io2, r.io3, config,
        )
        // GD25Q64EN (or P25Q16H ?)
    };

    embassy_futures::join::join4(gpio_task(r.gpio), radio(r.radio), acc(r.acc), gnss(r.gnss)).await;

    loop {
        panic!()
    }
}

enum RadioEvent {
    Rssi,
    Info,
}

static RADIO: Channel<ThreadModeRawMutex, RadioEvent, 1> = Channel::new();

async fn radio(r: Radio) {
    let mut config = spim::Config::default();
    config.frequency = spim::Frequency::M16;
    let spim = spim::Spim::new(r.spi, Irq, r.sck, r.miso, r.mosi, config);
    let ncs = gpio::Output::new(r.nss, High, Standard);
    let spi = unwrap!(embedded_hal_bus::spi::ExclusiveDevice::new(
        spim,
        ncs,
        embedded_hal_bus::spi::NoDelay
    ));
    let busy = gpio::Input::new(r.busy, Pull::None);
    let _int = gpio::Input::new(r.int, Pull::Down);
    let mut nreset = gpio::Output::new(r.nreset, Low, Standard);
    Timer::after_millis(1).await;
    nreset.set_high();
    let mut radio = unwrap!(lr11xx::Lr11xx::new(spi, busy).await);

    let eui = unwrap!(radio.chip_eui().await);
    info!("Radio EUI: {:x}", eui);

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
    let gnss = lr11xx::ops::RfSwitch::default().with_rfsw2(true);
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

    let cfg = lr11xx::ops::TcxoMode::builder()
        .with_delay(u24::new(164))
        .with_tune(lr11xx::ops::TcxoTune::V1p6)
        .build(); // V3p0?
    unwrap!(radio.set_tcxo_mode(cfg).await);

    let cfg = lr11xx::ops::LfClkConfig::builder()
        .with_sel(lr11xx::ops::LfClkSel::Crystal)
        .with_wait(true)
        .build();
    unwrap!(radio.config_lf_clock(cfg).await);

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

    unwrap!(radio.errors().await);
    unwrap!(radio.clear_errors().await);
    unwrap!(radio.clear_irq(lr11xx::ops::Interrupt::ALL).await);

    let freq = 868_000_000;
    let cfg = {
        use lr11xx::ops::RssiGain::*;
        if freq <= 600_000_000 {
            lr11xx::ops::RssiCalibration::builder()
                .with_gain_offset(0)
                .with_g4(P2dB0)
                .with_g5(P2dB0)
                .with_g6(P0dB5)
                .with_g7(P1dB5)
                .with_g8(Zero)
                .with_g9(N1dB0)
                .with_g10(N2dB0)
                .with_g11(N2dB0)
                .with_g12(P3dB0)
                .with_g13(P3dB0)
                .with_g13hp1(P3dB0)
                .with_g13hp2(P3dB0)
                .with_g13hp3(P3dB0)
                .with_g13hp4(P3dB0)
                .with_g13hp5(P1dB5)
                .with_g13hp6(P3dB0)
                .with_g13hp7(P3dB0)
                .build()
        } else if freq <= 2_000_000_000 {
            lr11xx::ops::RssiCalibration::builder()
                .with_gain_offset(2018)
                .with_g4(N1dB0)
                .with_g5(N2dB0)
                .with_g6(P1dB5)
                .with_g7(P2dB0)
                .with_g8(P3dB0)
                .with_g9(P2dB0)
                .with_g10(P3dB0)
                .with_g11(P3dB5)
                .with_g12(N4dB0)
                .with_g13(N3dB5)
                .with_g13hp1(N2dB0)
                .with_g13hp2(N4dB0)
                .with_g13hp3(N2dB0)
                .with_g13hp4(N2dB0)
                .with_g13hp5(N1dB0)
                .with_g13hp6(N2dB0)
                .with_g13hp7(N3dB5)
                .build()
        } else {
            lr11xx::ops::RssiCalibration::builder()
                .with_gain_offset(0)
                .with_g4(P2dB5)
                .with_g5(P2dB0)
                .with_g6(P1dB5)
                .with_g7(P2dB0)
                .with_g8(P1dB0)
                .with_g9(P1dB5)
                .with_g10(P1dB0)
                .with_g11(P1dB0)
                .with_g12(N4dB0)
                .with_g13(P3dB5)
                .with_g13hp1(P3dB0)
                .with_g13hp2(P3dB0)
                .with_g13hp3(P2dB5)
                .with_g13hp4(P2dB5)
                .with_g13hp5(P2dB0)
                .with_g13hp6(P3dB0)
                .with_g13hp7(P3dB0)
                .build()
        }
    };
    unwrap!(radio.set_rssi_calibration(cfg).await);

    info!("radio ready");
    loop {
        match RADIO.receive().await {
            RadioEvent::Info => {
                let _ = radio.status().await;
                let (status, interrupt) = unwrap!(radio.status().await);
                info!("{}", status);
                info!("{} {}", interrupt, unwrap!(radio.errors().await));
                // info!("temp {}", unwrap!(radio.temp().await));
                // info!("vbat {}", unwrap!(radio.vbat().await));
            }
            RadioEvent::Rssi => {
                unwrap!(radio.set_packet_type(lr11xx::ops::PacketType::LoRa).await);

                let freq = 868_000_000;
                unwrap!(radio.set_rf_frequency(freq).await);
                let cfg = lr11xx::ops::Band::Other(freq..freq);
                unwrap!(radio.calib_image(cfg).await);
                let cfg = lr11xx::ops::PaConfig::default().with_hp(false);
                unwrap!(radio.set_pa_config(cfg).await);
                let cfg = lr11xx::ops::TxParams::builder()
                    .with_ramp_time(Default::default())
                    .with_tx_power(14)
                    .build();
                unwrap!(radio.set_tx_params(cfg).await);
                let cfg = lr11xx::ops::FallbackMode::default();
                unwrap!(radio.set_rx_tx_fallback_mode(cfg).await);
                unwrap!(radio.set_rx_boosted(false).await);
                let cfg = lr11xx::ops::LoRaModulation::builder()
                    .with_sf(lr11xx::ops::SpreadingFactor::SF7)
                    .with_bwl(lr11xx::ops::LoRaBandwidth::KHz125)
                    .with_cr(lr11xx::ops::CodingRate::Short45)
                    .with_low_data_rate_optimize(true)
                    .build();
                unwrap!(radio.set_lora_modulation(cfg).await);
                let cfg = lr11xx::ops::LoRaPacket::builder()
                    .with_preamble_length(8)
                    .with_header_implicit(false)
                    .with_payload_length(7)
                    .with_crc(false)
                    .with_invert_iq(false)
                    .build();
                unwrap!(radio.set_lora_packet(cfg).await);
                unwrap!(radio.set_lora_sync_word(0x12).await);

                for freq in (865_000_000..=868_000_000).step_by(200_000) {
                    unwrap!(radio.set_rf_frequency(freq).await);
                    unwrap!(radio.set_rx(u24::MAX).await); // continuous
                    Timer::after_millis(1).await; // T_SET_RX_TO_VALID_RSSI
                    let mut levels = [0u8; 32];
                    for _ in 0..100 {
                        Timer::after_micros(800).await; // stable RSSI
                        let q = unwrap!(radio.rssi_inst().await) as i32; // -0.5 dBm
                        let q = (((216 - q) / 4) as usize).max(0).min(levels.len() - 1);
                        levels[q] += 1;
                    }
                    unwrap!(radio.standby(true).await);
                    info!("{}: {}", freq, levels);
                }
            }
        }
    }
}

enum AccEvent {
    Info,
}

static ACC: Channel<ThreadModeRawMutex, AccEvent, 1> = Channel::new();

async fn acc(r: Acc) {
    let config = twim::Config::default();
    static TX_RAM_BUFFER: ConstStaticCell<[u8; 16]> = ConstStaticCell::new([0; _]);
    let mut int1 = gpio::Input::new(r.int, Pull::Up);
    let _en = gpio::Output::new(r.en, High, Standard);
    Timer::after_millis(10).await; // Tstart
    let i2c = twim::Twim::new(r.twi, Irq, r.sda, r.scl, config, TX_RAM_BUFFER.take());
    let mut acc = unwrap!(Qma6100p::new(i2c, qma6100p::Address::Low.into()).await);

    unwrap!(acc.set_soft_reset(true).await);
    Timer::after_millis(5).await;
    unwrap!(acc.set_soft_reset(false).await);
    Timer::after_millis(10).await;
    assert_eq!(acc.chip_id().await, Ok(qma6100p::QMA6100P_CHIP_ID));
    unwrap!(acc.set_pm(qma6100p::Pm::default().with_active(true)).await);
    let cfg = qma6100p::Pm::default()
        .with_active(true)
        .with_mclk_sel(u4::new(4));
    unwrap!(acc.set_pm(cfg).await);
    // unwrap!(acc.magic().await);
    let cfg = qma6100p::Fsr::default().with_range(qma6100p::Range::G32);
    unwrap!(acc.set_fsr(cfg).await);
    let cfg = qma6100p::IntPinCfg::default()
        .with_active_high(0, false)
        .with_open_drain(0, true);
    unwrap!(acc.set_int_pin_cfg(cfg).await);
    let cfg = qma6100p::IntCfg::default()
        .with_latch(true)
        .with_rd_clr(true);
    unwrap!(acc.set_int_cfg(cfg).await);
    let cfg = qma6100p::IntEn::default()
        .with_any_mot(0, true)
        .with_any_mot(1, true)
        .with_any_mot(2, true);
    unwrap!(acc.set_int_en(cfg).await);
    let cfg = qma6100p::IntMap::default().with_any_mot(true);
    unwrap!(acc.set_int_map(qma6100p::IntIdx::Int1, cfg).await);
    info!("ACC ready");
    loop {
        match select(int1.wait_for_falling_edge(), ACC.receive()).await {
            Either::First(_) | Either::Second(AccEvent::Info) => {
                info!("acc event {:x}", unwrap!(acc.int_st().await).raw_value());
                info!("acc event {}", unwrap!(acc.data().await));
            }
        }
    }
}

async fn gnss(r: Gnss) {
    let _en = gpio::Output::new(r.en, Low, Standard);
    let _vrtc_en = gpio::Output::new(r.vrtc_en, Low, Standard);
    let _reset = gpio::Output::new(r.reset, Low, Standard);
    let _nreset_out = gpio::Input::new(r.resetb_out, Pull::Up);
    let _sleep_int = gpio::Output::new(r.sleep_int, Low, Standard);
    let _rtc_int = gpio::Output::new(r.rtc_int, Low, Standard);
    let mut config = uarte::Config::default();
    config.baudrate = uarte::Baudrate::BAUD115200;
    static RX_BUFFER: ConstStaticCell<[u8; 256]> = ConstStaticCell::new([0; _]);
    static TX_BUFFER: ConstStaticCell<[u8; 256]> = ConstStaticCell::new([0; _]);
    let mut uart = buffered_uarte::BufferedUarte::new(
        r.uart,
        r.timer,
        r.ppi0,
        r.ppi1,
        r.ppig,
        r.rx,
        r.tx,
        Irq,
        config,
        RX_BUFFER.take(),
        TX_BUFFER.take(),
    );
    // ag3335mn
    let mut buf = [0; 128];
    let mut nmea = nmea0183::Parser::new();
    loop {
        let len = unwrap!(uart.read(&mut buf).await);
        // let sentence = expect!(core::str::from_utf8(&buf[..len]), "str");
        for msg in nmea.parse_from_bytes(&buf[..len]) {
            info!("{}", defmt::Debug2Format(&msg));
        }

        //expect!(nmea.parse(sentence), "nmea");
        //info!("NMEA {}", &nmea);
    }
}

async fn gpio_task(r: Gpio) {
    let mut led_green = gpio::Output::new(r.led, Low, Standard);
    let btn = gpio::Input::new(r.button, Pull::Down);
    let mut btn = Classify::new(
        Debounce::new(btn, Duration::from_millis(30)),
        Duration::from_millis(300),
        Duration::from_millis(3000),
    );

    let mut buzzer_en = gpio::Output::new(r.buzzer_en, Low, Standard);
    let mut config = pwm::Config::default();
    config.prescaler = pwm::Prescaler::Div128; // 128/16 MHz = 8 µs
    config.sequence_load = pwm::SequenceLoad::Waveform; // ch0, ch1, ch2, period
    let mut seq_cfg = pwm::SequenceConfig::default();
    seq_cfg.refresh = 100; // in periods
    let mut pwm = unwrap!(pwm::SequencePwm::new_1ch(r.pwm, r.pwm_pin, config));
    const Q: u16 = 4;
    let seq_words = [
        [16 * Q / 2, 0, 0, 16 * Q],
        [12 * Q / 2, 0, 0, 12 * Q],
        [9 * Q / 2, 0, 0, 8 * Q],
        [0, 0, 0, 0],
    ];
    let seq = pwm::SingleSequencer::new(&mut pwm, seq_words.as_flattened(), seq_cfg);
    buzzer_en.set_high();
    unwrap!(seq.start(pwm::SingleSequenceMode::Times(1)));
    Timer::after_secs(1).await;
    seq.stop();
    buzzer_en.set_low();

    let led = async {
        loop {
            led_green.set_high();
            Timer::after_millis(5).await;
            led_green.set_low();
            Timer::after_millis(995).await;
        }
    };

    let button = async {
        loop {
            let press = btn.next().await;
            info!("Press {}", press);
            match press {
                Press::Short(1) => RADIO.try_send(RadioEvent::Info).ok(),
                Press::Short(2) => RADIO.try_send(RadioEvent::Rssi).ok(),
                Press::Short(3) => ACC.try_send(AccEvent::Info).ok(),
                Press::Short(_) => Some(()),
                Press::Long => {
                    // const DFU_MAGIC_SERIAL_ONLY_RESET: u8 = 0x4e;
                    const DFU_MAGIC_UF2_RESET: u8 = 0x57;
                    // const DFU_MAGIC_OTA_RESET: u8 = 0xA8;
                    pac::POWER
                        .gpregret()
                        .write(|w| w.set_gpregret(DFU_MAGIC_UF2_RESET));
                    cortex_m::peripheral::SCB::sys_reset();
                }
                Press::VeryLong => panic!(),
            };
        }
    };
    embassy_futures::join::join(led, button).await;
}

type MyDriver = usb::Driver<'static, HardwareVbusDetect>;

#[embassy_executor::task]
async fn usb(mut device: UsbDevice<'static, MyDriver>) {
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
        echo(&mut cdc).await.ok();
    }
}

async fn echo(cdc: &mut CdcAcmClass<'static, MyDriver>) -> Result<(), Disconnected> {
    cdc.wait_connection().await;
    let mut buf = [0; 64];
    loop {
        cdc.write_packet(b"-").await?;
        let n = cdc.read_packet(&mut buf).await?;
        let data = &buf[..n];
        cdc.write_packet(data).await?;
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

#[panic_handler]
fn panic(_info: &core::panic::PanicInfo) -> ! {
    embassy_nrf::power::set_system_off();
    loop {}
}
