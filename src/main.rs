#![no_std]
#![no_main]

use defmt::*;
use embassy_nrf::{
    bind_interrupts, gpio, interrupt, peripherals, pwm, qspi, saadc, spim, twim, uarte,
};
use embassy_time::Timer;
use {defmt_rtt as _, panic_probe as _};

bind_interrupts!(struct Irqs {
    UARTE0 => uarte::InterruptHandler<peripherals::UARTE0>;
    UARTE1 => uarte::InterruptHandler<peripherals::UARTE1>;
    SPI2 => spim::InterruptHandler<peripherals::SPI2>;
    TWISPI0 => twim::InterruptHandler<peripherals::TWISPI0>;
    SAADC => saadc::InterruptHandler;
    QSPI => qspi::InterruptHandler<peripherals::QSPI>;
});

#[embassy_executor::main]
async fn main(_spawner: embassy_executor::Spawner) {
    let mut p = {
        let mut config = embassy_nrf::config::Config::default();
        // P0/P1/P4 reserved for softdevice
        config.gpiote_interrupt_priority = interrupt::Priority::P2;
        config.time_interrupt_priority = interrupt::Priority::P2;
        embassy_nrf::init(config)
    };

    let mut led_green = gpio::Output::new(p.P0_24, gpio::Level::Low, gpio::OutputDrive::Standard);
    let mut _led_red = gpio::Output::new(p.P0_03, gpio::Level::Low, gpio::OutputDrive::Standard); // NC?
    let _button = gpio::Input::new(p.P0_06, gpio::Pull::Down);

    let mut _debug = {
        let mut config = uarte::Config::default();
        config.baudrate = uarte::Baudrate::BAUD115200;
        uarte::Uarte::new(p.UARTE0, p.P0_17, p.P0_16, Irqs, config)
    };

    let mut _sense = {
        let _en = gpio::Output::new(p.P1_06, gpio::Level::Low, gpio::OutputDrive::Standard);
        let config = saadc::Config::default();
        let channel_config = [
            saadc::ChannelConfig::single_ended(p.P0_04.reborrow()), // AIN1 VCC
            saadc::ChannelConfig::single_ended(p.P0_31.reborrow()), // AIN7 NTC
            saadc::ChannelConfig::single_ended(p.P0_29.reborrow()), // AIN5 PHOTO
            saadc::ChannelConfig::single_ended(p.P0_02.reborrow()), // AIN0 BAT
            saadc::ChannelConfig::single_ended(p.P0_05.reborrow()), // AIN3 CHARGER DETECT
        ];
        saadc::Saadc::new(p.SAADC, Irqs, config, channel_config)
    };

    let _charger_detect = gpio::Input::new(p.P0_05, gpio::Pull::None);
    let _charger_done = gpio::Input::new(p.P1_04, gpio::Pull::None);
    let _charger_charge = gpio::Input::new(p.P1_03, gpio::Pull::None);

    let _buzzer = {
        let _en = gpio::Output::new(p.P1_05, gpio::Level::Low, gpio::OutputDrive::Standard);
        let pwm = pwm::SimplePwm::new_1ch(p.PWM0, p.P0_25);
        pwm.set_prescaler(pwm::Prescaler::Div128);
        pwm.set_max_duty(32767);
        pwm
    };

    let _acc = {
        let config = twim::Config::default();
        static RAM_BUFFER: static_cell::ConstStaticCell<[u8; 16]> =
            static_cell::ConstStaticCell::new([0; 16]);
        let i2c = twim::Twim::new(p.TWISPI0, Irqs, p.P0_26, p.P0_27, config, RAM_BUFFER.take());
        let _pwr = gpio::Output::new(p.P1_07, gpio::Level::Low, gpio::OutputDrive::Standard);
        let _int1 = gpio::Input::new(p.P0_02, gpio::Pull::None);
        i2c
        // qma6100p
    };

    let _gnss = {
        let _en = gpio::Output::new(p.P1_11, gpio::Level::Low, gpio::OutputDrive::Standard);
        let _vrtc_en = gpio::Output::new(p.P0_08, gpio::Level::Low, gpio::OutputDrive::Standard);
        let _reset = gpio::Output::new(p.P1_15, gpio::Level::Low, gpio::OutputDrive::Standard);
        let _nreset_out = gpio::Input::new(p.P1_14, gpio::Pull::Up);
        let _sleep_int = gpio::Output::new(p.P1_12, gpio::Level::Low, gpio::OutputDrive::Standard);
        let _rtc_int = gpio::Output::new(p.P0_15, gpio::Level::Low, gpio::OutputDrive::Standard);
        let mut config = uarte::Config::default();
        config.baudrate = uarte::Baudrate::BAUD115200;
        uarte::Uarte::new(p.UARTE1, p.P0_14, p.P0_13, Irqs, config)
        // ag3335
    };

    let _flash = {
        let _en = gpio::Output::new(p.P1_13, gpio::Level::Low, gpio::OutputDrive::Standard);
        let mut config = qspi::Config::default();
        config.capacity = 8 * 1024 * 1024; // 8 MB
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
        let ncs = gpio::Output::new(p.P0_12, gpio::Level::High, gpio::OutputDrive::Standard);
        let spi =
            embedded_hal_bus::spi::ExclusiveDevice::new(spim, ncs, embedded_hal_bus::spi::NoDelay);
        let busy = gpio::Input::new(p.P0_07, gpio::Pull::None);
        let _dio9 = gpio::Input::new(p.P1_01, gpio::Pull::Down); // irq
        let mut nreset = gpio::Output::new(p.P1_10, gpio::Level::Low, gpio::OutputDrive::Standard);
        Timer::after_millis(1).await;
        nreset.set_high();
        unwrap!(lr11xx::Lr11xx::new(spi, busy).await)
    };

    for _ in 0..10 {
        led_green.set_high();
        Timer::after_millis(300).await;
        // unwrap!(uart.write(&buf).await);
        // unwrap!(uart.read(&mut buf).await);
        led_green.set_low();
        Timer::after_millis(300).await;
    }

    embassy_nrf::power::set_system_off();
}
