#![no_std]
#![doc = include_str!("../README.md")]

use arbitrary_int::{u2, u3, u4, u14, u24, u48};
use bitbybit::{bitenum, bitfield};
use embedded_hal_async::i2c::{I2c, Operation, SevenBitAddress};

#[bitenum(u8)]
pub enum Register {
    ChipId = 0x00,
    Data = 0x01,
    StepCounter = 0x07,
    IntSt = 0x09,
    FifoSt = 0x0e,
    Fsr = 0x0f,
    Bw = 0x10,
    Pm = 0x11,
    StepCfg = 0x12,
    IntEn = 0x16,
    IntMap = 0x19,
    StepCfg1 = 0x1d,
    IntPinCfg = 0x20,
    IntCfg = 0x21,
    Raise = 0x22,
    OsCust = 0x27,
    Tap = 0x2a,
    MotCfg = 0x2c,
    RstMot = 0x30,
    FifoWm = 0x31,
    St = 0x32,
    Internal = 0x33,
    Threshold = 0x34,
    SReset = 0x36,
    Image = 0x37,
    FifoCfg = 0x3e,
}

#[bitfield(u48, debug, defmt_fields)]
pub struct Data {
    #[bit(0, r)]
    new_x: bool,
    #[bits(2..=15, r)]
    x: u14,
    #[bit(16, r)]
    new_y: bool,
    #[bits(18..=31, r)]
    y: u14,
    #[bit(32, r)]
    new_z: bool,
    #[bits(34..=47, r)]
    z: u14,
}

impl Data {
    pub fn to_si(self, range: Range) -> [f32; 3] {
        let lsb = range.lsb() * 4.0;
        [
            (self.x().value() << 2) as i16 as f32 * lsb,
            (self.y().value() << 2) as i16 as f32 * lsb,
            (self.z().value() << 2) as i16 as f32 * lsb,
        ]
    }
}

#[bitfield(u8, default = 0)]
pub struct Pm {
    #[bits(0..=3, rw)]
    mclk_sel: u4,
    #[bits(4..=5, rw)]
    t_rstb_sinc_sel: u2,
    #[bit(7, rw)]
    mode: bool,
}

#[bitfield(u8, default = 0)]
pub struct Fsr {
    #[bits(0..=3, rw)]
    range: Option<Range>,
    #[bit(7, rw)]
    en_16b: bool,
}

#[bitenum(u4)]
#[derive(Default, defmt::Format, Debug)]
pub enum Range {
    #[default]
    G2 = 0x1,
    G4 = 0x2,
    G8 = 0x4,
    G16 = 0x8,
    G32 = 0xf,
}

impl Range {
    pub fn lsb(self) -> f32 {
        ((1 << (14
            - 1
            - match self {
                Self::G2 => 1,
                Self::G4 => 2,
                Self::G8 => 3,
                Self::G16 => 4,
                Self::G32 => 5,
            })) as f32)
            .recip()
    }
}

#[bitenum(u2)]
#[derive(Default)]
pub enum FifoMode {
    #[default]
    Bypass = 0,
    Fifo = 1,
    Stream = 2,
}

#[bitfield(u8, default = 0x07)]
pub struct FifoCfg {
    #[bit(0, rw)]
    en: [bool; 3],
    #[bits(3..=5, rw)]
    map: u3,
    #[bits(6..=7, rw)]
    mode: Option<FifoMode>,
}

#[bitfield(u24, default = 0)]
pub struct IntEn {
    #[bit(0, rw)]
    q_tap: bool,
    #[bit(1, rw)]
    raise: bool,
    #[bit(2, rw)]
    hd: bool,
    #[bit(3, rw)]
    step: bool,
    #[bit(4, rw)]
    t_tap: bool,
    #[bit(5, rw)]
    d_tap: bool,
    #[bit(6, rw)]
    sig_step: bool,
    #[bit(7, rw)]
    s_tap: bool,
    #[bit(12, rw)]
    data: bool,
    #[bit(13, rw)]
    fifo_full: bool,
    #[bit(14, rw)]
    fwm: bool,
    #[bit(16, rw)]
    any_mot: [bool; 3],
    #[bit(21, rw)]
    no_mot: [bool; 3],
}

#[bitfield(u16, default = 0)]
pub struct IntMap {
    #[bit(0, rw)]
    sig_mot: bool,
    #[bit(1, rw)]
    raise: bool,
    #[bit(2, rw)]
    hd: bool,
    #[bit(3, rw)]
    step: bool,
    #[bit(4, rw)]
    t_tap: bool,
    #[bit(5, rw)]
    d_tap: bool,
    #[bit(6, rw)]
    sig_step: bool,
    #[bit(7, rw)]
    s_tap: bool,
    #[bit(8, rw)]
    any_mot: bool,
    #[bit(9, rw)]
    q_tap: bool,
    #[bit(12, rw)]
    data: bool,
    #[bit(13, rw)]
    fifo_full: bool,
    #[bit(14, rw)]
    fwm: bool,
    #[bit(15, rw)]
    no_mot: bool,
}

#[bitfield(u8, default = 0x05)]
pub struct IntPinCfg {
    #[bit(0, rw, stride = 2)]
    active_high: [bool; 2],
    #[bit(1, rw, stride = 2)]
    open_drain: [bool; 2],
}

#[bitfield(u8, default = 0x00)]
pub struct IntCfg {
    #[bit(0, rw)]
    latch: bool,
    #[bit(1, rw)]
    latch_step: bool,
    #[bit(7, rw)]
    rd_clr: bool,
}

#[bitenum(u8)]
pub enum Address {
    Gnd = 0x12,
    Vdd = 0x13,
}

impl From<Address> for SevenBitAddress {
    fn from(value: Address) -> Self {
        value.raw_value()
    }
}

pub struct Qma6100p<I> {
    i2c: I,
    address: SevenBitAddress,
}

impl<I: I2c> Qma6100p<I> {
    pub async fn new(i2c: I, address: SevenBitAddress) -> Option<Self> {
        let mut s = Self { i2c, address };
        matches!(s.chip_id().await, Ok(0x90)).then_some(s)
    }

    async fn write(&mut self, reg: Register, write: &[u8]) -> Result<(), I::Error> {
        self.i2c
            .transaction(
                self.address,
                &mut [
                    Operation::Write(&reg.raw_value().to_be_bytes()),
                    Operation::Write(write),
                ],
            )
            .await
    }

    async fn read(&mut self, op: Register, read: &mut [u8]) -> Result<(), I::Error> {
        self.i2c
            .write_read(self.address, &op.raw_value().to_be_bytes(), read)
            .await
    }
}

impl<I: I2c> Qma6100p<I> {
    pub async fn chip_id(&mut self) -> Result<u8, I::Error> {
        let mut chip_id = [0];
        self.read(Register::ChipId, &mut chip_id).await?;
        Ok(u8::from_be_bytes(chip_id))
    }

    pub async fn reset(&mut self) -> Result<(), I::Error> {
        self.write(Register::SReset, &[0xb6]).await?;
        self.write(Register::SReset, &[0]).await
    }

    pub async fn data(&mut self) -> Result<Data, I::Error> {
        let mut data = [0; 6];
        self.read(Register::Data, &mut data).await?;
        Ok(Data::new_with_raw_value(u48::from_be_bytes(data)))
    }

    pub async fn nvm_load(&mut self) -> Result<(), I::Error> {
        let mut data = [0];
        self.read(Register::Internal, &mut data).await?;
        data[0] |= 1 << 3;
        self.write(Register::Internal, &data).await
    }

    pub async fn pm(&mut self) -> Result<Pm, I::Error> {
        let mut data = [0];
        self.read(Register::Pm, &mut data).await?;
        Ok(Pm::new_with_raw_value(u8::from_be_bytes(data)))
    }

    pub async fn set_pm(&mut self, pm: Pm) -> Result<(), I::Error> {
        self.write(Register::Pm, &pm.raw_value().to_be_bytes())
            .await
    }

    pub async fn set_active(&mut self, active: bool) -> Result<(), I::Error> {
        let pm = self.pm().await?;
        self.set_pm(pm.with_mode(active)).await
    }

    pub async fn fsr(&mut self) -> Result<Fsr, I::Error> {
        let mut data = [0];
        self.read(Register::Fsr, &mut data).await?;
        Ok(Fsr::new_with_raw_value(u8::from_be_bytes(data)))
    }

    pub async fn set_fsr(&mut self, fsr: Fsr) -> Result<(), I::Error> {
        self.write(Register::Fsr, &fsr.raw_value().to_be_bytes())
            .await
    }

    pub async fn fifo_cfg(&mut self) -> Result<FifoCfg, I::Error> {
        let mut data = [0];
        self.read(Register::FifoCfg, &mut data).await?;
        Ok(FifoCfg::new_with_raw_value(u8::from_be_bytes(data)))
    }

    pub async fn set_fifo_cfg(&mut self, fifo_cfg: FifoCfg) -> Result<(), I::Error> {
        self.write(Register::FifoCfg, &fifo_cfg.raw_value().to_be_bytes())
            .await
    }

    pub async fn int_en(&mut self) -> Result<IntEn, I::Error> {
        let mut data = [0; 3];
        self.read(Register::IntEn, &mut data).await?;
        Ok(IntEn::new_with_raw_value(u24::from_be_bytes(data)))
    }

    pub async fn set_int_en(&mut self, int_en: IntEn) -> Result<(), I::Error> {
        self.write(Register::IntEn, &int_en.raw_value().to_be_bytes())
            .await
    }

    pub async fn int_map(&mut self) -> Result<[IntMap; 2], I::Error> {
        let mut data = [0; 4];
        self.read(Register::IntMap, &mut data).await?;
        Ok([
            IntMap::new_with_raw_value(u16::from_be_bytes([data[0], data[1]])),
            IntMap::new_with_raw_value(u16::from_be_bytes([data[2], data[3]])),
        ])
    }

    pub async fn set_int_map(&mut self, int_map: [IntMap; 2]) -> Result<(), I::Error> {
        let mut data = [0; 4];
        data[..2].copy_from_slice(&int_map[0].raw_value.to_be_bytes());
        data[2..].copy_from_slice(&int_map[1].raw_value.to_be_bytes());
        self.write(Register::IntMap, &data).await
    }

    pub async fn int_pin_cfg(&mut self) -> Result<IntPinCfg, I::Error> {
        let mut data = [0];
        self.read(Register::IntPinCfg, &mut data).await?;
        Ok(IntPinCfg::new_with_raw_value(u8::from_be_bytes(data)))
    }

    pub async fn set_int_pin_cfg(&mut self, int_pin_cfg: IntPinCfg) -> Result<(), I::Error> {
        self.write(Register::IntPinCfg, &int_pin_cfg.raw_value().to_be_bytes())
            .await
    }

    pub async fn int_cfg(&mut self) -> Result<IntCfg, I::Error> {
        let mut data = [0];
        self.read(Register::IntCfg, &mut data).await?;
        Ok(IntCfg::new_with_raw_value(u8::from_be_bytes(data)))
    }

    pub async fn set_int_cfg(&mut self, int_cfg: IntCfg) -> Result<(), I::Error> {
        self.write(Register::IntCfg, &int_cfg.raw_value().to_be_bytes())
            .await
    }
}
