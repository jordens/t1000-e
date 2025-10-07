#![no_std]
#![no_main]

use defmt::{info, panic, unwrap};
use embassy_nrf::{
    bind_interrupts,
    gpio::{
        self,
        Level::{High, Low},
        OutputDrive::Standard,
        Pull,
    },
    interrupt, pac, peripherals, pwm, qspi, saadc, spim, twim, uarte,
    usb::{self, vbus_detect::HardwareVbusDetect},
};
use embassy_time::Timer;
use embassy_usb::{
    UsbDevice,
    class::cdc_acm::{self, CdcAcmClass},
    driver::EndpointError,
};
use static_cell::{ConstStaticCell, StaticCell};
use {defmt_rtt as _, panic_probe as _};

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

#[embassy_executor::main]
async fn main(spawner: embassy_executor::Spawner) {
    let p = {
        let mut config = embassy_nrf::config::Config::default();
        // P0/P1/P4 reserved for softdevice
        config.gpiote_interrupt_priority = interrupt::Priority::P2;
        config.time_interrupt_priority = interrupt::Priority::P2;
        embassy_nrf::init(config)
    };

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

        static CONFIG_DESC: StaticCell<[u8; 256]> = StaticCell::new();
        static BOS_DESC: StaticCell<[u8; 256]> = StaticCell::new();
        static MSOS_DESC: StaticCell<[u8; 128]> = StaticCell::new();
        static CONTROL_BUF: StaticCell<[u8; 128]> = StaticCell::new();
        let mut builder = embassy_usb::Builder::new(
            driver,
            config,
            &mut CONFIG_DESC.init([0; 256])[..],
            &mut BOS_DESC.init([0; 256])[..],
            &mut MSOS_DESC.init([0; 128])[..],
            &mut CONTROL_BUF.init([0; 128])[..],
        );

        static STATE: StaticCell<cdc_acm::State> = StaticCell::new();
        let class = CdcAcmClass::new(&mut builder, STATE.init(cdc_acm::State::new()), 64);
        let usb = builder.build();
        unwrap!(spawner.spawn(usb_task(usb)));
        unwrap!(spawner.spawn(echo_task(class)));
    }

    let mut led_green = gpio::Output::new(p.P0_24, Low, Standard);
    let mut _led_red = gpio::Output::new(p.P0_03, Low, Standard); // NC?
    let _button = gpio::Input::new(p.P0_06, Pull::Down);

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
        let pwm = pwm::SimplePwm::new_1ch(p.PWM0, p.P0_25);
        pwm.set_prescaler(pwm::Prescaler::Div128);
        pwm.set_max_duty(32767);
        pwm
    };

    let _acc = {
        let config = twim::Config::default();
        static RAM_BUFFER: ConstStaticCell<[u8; 16]> = ConstStaticCell::new([0; 16]);
        let i2c = twim::Twim::new(p.TWISPI0, Irqs, p.P0_26, p.P0_27, config, RAM_BUFFER.take());
        let _pwr = gpio::Output::new(p.P1_07, Low, Standard);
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

    let mut _radio = {
        let mut config = spim::Config::default();
        config.frequency = spim::Frequency::M16;
        let spim = spim::Spim::new(p.SPI2, Irqs, p.P0_11, p.P1_08, p.P1_09, config);
        let ncs = gpio::Output::new(p.P0_12, High, Standard);
        let spi =
            embedded_hal_bus::spi::ExclusiveDevice::new(spim, ncs, embedded_hal_bus::spi::NoDelay);
        let busy = gpio::Input::new(p.P0_07, Pull::None);
        let _dio9 = gpio::Input::new(p.P1_01, Pull::Down); // irq
        let mut nreset = gpio::Output::new(p.P1_10, Low, Standard);
        Timer::after_millis(1).await;
        nreset.set_high();
        unwrap!(lr11xx::Lr11xx::new(spi, busy).await)
    };

    for _ in 0..10 {
        led_green.set_high();
        Timer::after_millis(200).await;
        led_green.set_low();
        Timer::after_millis(200).await;
    }

    embassy_nrf::power::set_system_off();
}

type MyDriver = usb::Driver<'static, HardwareVbusDetect>;

#[embassy_executor::task]
async fn usb_task(mut device: UsbDevice<'static, MyDriver>) {
    device.run().await;
}

#[embassy_executor::task]
async fn echo_task(mut class: CdcAcmClass<'static, MyDriver>) {
    loop {
        class.wait_connection().await;
        let _ = echo(&mut class).await;
    }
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

async fn echo(class: &mut CdcAcmClass<'static, MyDriver>) -> Result<(), Disconnected> {
    let mut buf = [0; 64];
    loop {
        let n = class.read_packet(&mut buf).await?;
        let data = &buf[..n];
        info!("data: {:x}", data);
        class.write_packet(data).await?;
    }
}
