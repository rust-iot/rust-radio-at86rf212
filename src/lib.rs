//! AT86RF212 Radio Driver
//!
//! This library implements a driver for the Atmel / Microchip AT86RF212 sub-GHz
//! IEEE 802.15.4 radio IC, for use with
//! [embedded-hal](https://github.com/rust-embedded/embedded-hal) implementations.
//!
//! Operating functions are implemented as traits from the [radio] package.
//!
//! See also:
//! - <https://github.com/ryankurte/libat86rf212>
//!
// Copyright 2018-2026 Ryan Kurte

#![no_std]

#[cfg(any(test, feature = "util"))]
extern crate std;

use core::fmt::Debug;

use embedded_hal::delay::DelayNs;
use embedded_hal::spi::{Mode, Phase, Polarity};

use radio::{BasicInfo, Channel as _, Interrupts as _, State as _};

mod log;
use crate::log::{Hex, debug, warn};

pub mod base;
use base::Base;

pub mod device;
use device::{CCAMode, Irqs, State, TrxCmd, TrxStatus, defaults};

pub mod regs;
pub use regs::Register;

pub mod prelude;

/// AT86RF212 SPI operating mode
pub const MODE: Mode = Mode {
    polarity: Polarity::IdleLow,
    phase: Phase::CaptureOnFirstTransition,
};

/// AT86RF212 error type
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "thiserror", derive(thiserror::Error))]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error<SpiErr: Debug, PinErr: Debug> {
    #[cfg_attr(feature = "thiserror", error("SPI error: {0:?}"))]
    /// Communication error
    Spi(SpiErr),

    #[cfg_attr(feature = "thiserror", error("Pin error: {0:?}"))]
    /// Pin control error
    Pin(PinErr),

    #[cfg_attr(feature = "thiserror", error("Invalid part number: 0x{0:02x}"))]
    /// Invalid part error
    InvalidPart(u8),

    #[cfg_attr(feature = "thiserror", error("Invalid length: {0}"))]
    /// Length error (mismatch or length exceeds allowable)
    InvalidLength(usize),

    #[cfg_attr(feature = "thiserror", error("Command failed after maximum retries"))]
    /// Command failed after MAX_RETRIES
    MaxRetries,

    #[cfg_attr(feature = "thiserror", error("PLL lock failed"))]
    /// PLL locking error
    PLLLock,

    #[cfg_attr(feature = "thiserror", error("Digital voltage error"))]
    /// Digital voltage error
    DigitalVoltage,

    #[cfg_attr(feature = "thiserror", error("Analogue voltage error"))]
    /// Analogue voltage error
    AnalogueVoltage,

    #[cfg_attr(feature = "thiserror", error("Unsupported state or command"))]
    /// Unsupported state or command
    Unsupported,

    #[cfg_attr(
        feature = "thiserror",
        error("Unexpected register value (reg: 0x{0:02x} val: 0x{1:02x})")
    )]
    /// Unexpected register value
    UnexpectedValue(u8, u8),

    #[cfg_attr(feature = "thiserror", error("Received packet CRC invalid"))]
    /// Received packet failed CRC check
    Crc,
}

/// AT86RF212 device configuration
#[derive(Clone, PartialEq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Config {
    /// Radio channel
    pub channel: u8,
    /// Clear Channel Assessment (CCA) mode
    pub cca_mode: CCAMode,
    /// Automatically generate the FCS on transmit, and check / strip this on receive
    pub auto_crc: bool,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            channel: defaults::CHANNEL,
            cca_mode: defaults::CCA_MODE,
            auto_crc: true,
        }
    }
}

/// Part information
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Info {
    /// Part number (0x07 for the AT86RF212)
    pub part: u8,
    /// Part revision
    pub ver: u8,
    /// JEDEC manufacturer ID (lower 16 bits)
    pub mfr: u16,
}

/// AT86RF212 device object
///
/// Operating functions are implemented as traits from the [radio] package
pub struct At86Rf212<B: Base> {
    hal: B,
    auto_crc: bool,
    sleeping: bool,
}

impl<B> At86Rf212<B>
where
    B: Base,
{
    /// Create and initialise a new radio instance using the provided [`Base`]
    pub fn new(hal: B, config: Config) -> Result<Self, Error<B::SpiErr, B::PinErr>> {
        let mut s = Self {
            hal,
            auto_crc: config.auto_crc,
            sleeping: false,
        };

        debug!("Connecting to device");

        // Disable sleep mode and reset the device
        s.hal.reset()?;

        // Check communication
        let who = s.reg_read(Register::PART_NUM)?;
        if who != device::PART_NUM {
            warn!("Init failed, unexpected part number: 0x{:02x}", who);
            return Err(Error::InvalidPart(who));
        }

        // Disable TRX
        s.set_state(State::Idle)?;

        // Check digital voltage is ok
        let v = s.reg_read(Register::VREG_CTRL)?;
        if v & regs::VREG_CTRL_DVDD_OK_MASK == 0 {
            return Err(Error::DigitalVoltage);
        }

        // Set default channel
        s.set_channel(&config.channel)?;

        // Set default CCA mode
        s.set_cca_mode(config.cca_mode)?;

        // Enable CSMA-CA
        // Set binary exponentials
        s.reg_write(
            Register::CSMA_BE,
            (defaults::MINBE << regs::CSMA_BE_MIN_SHIFT)
                | (defaults::MAXBE << regs::CSMA_BE_MAX_SHIFT),
        )?;

        // Set max CMSA retries
        s.reg_update(
            Register::XAH_CTRL_0,
            regs::XAH_CTRL_MAX_CSMA_RETRIES_MASK,
            defaults::MAX_CSMA_BACKOFFS << regs::XAH_CTRL_MAX_CSMA_RETRIES_SHIFT,
        )?;

        // Enable promiscuous mode auto ack
        s.reg_update(
            Register::XAH_CTRL_1,
            regs::XAH_CTRL_1_AACK_PROM_MODE_MASK,
            1 << regs::XAH_CTRL_1_AACK_PROM_MODE_SHIFT,
        )?;

        // Configure auto-crc for transmit mode, and enable IRQ_MASK_MODE so
        // masked interrupts are still reported via IRQ_STATUS for polling
        s.reg_update(
            Register::TRX_CTRL_1,
            regs::TRX_CTRL1_TX_AUTO_CRC_ON_MASK | regs::TRX_CTRL1_IRQ_MASK_MODE_MASK,
            ((s.auto_crc as u8) << regs::TRX_CTRL1_TX_AUTO_CRC_ON_SHIFT)
                | (1 << regs::TRX_CTRL1_IRQ_MASK_MODE_SHIFT),
        )?;

        // Enable dynamic frame buffer protection
        s.reg_update(
            Register::TRX_CTRL_2,
            regs::TRX_CTRL2_RX_SAFE_MODE_MASK,
            1 << regs::TRX_CTRL2_RX_SAFE_MODE_SHIFT,
        )?;

        // Disable interrupts until these are required
        s.set_irq_mask(Irqs::empty())?;

        Ok(s)
    }

    /// Read device information
    pub fn info(&mut self) -> Result<Info, Error<B::SpiErr, B::PinErr>> {
        let i = Info {
            part: self.reg_read(Register::PART_NUM)?,
            ver: self.reg_read(Register::VERSION_NUM)?,
            mfr: u16::from_le_bytes([
                self.reg_read(Register::MAN_ID_0)?,
                self.reg_read(Register::MAN_ID_1)?,
            ]),
        };

        debug!(
            "Device info: part: 0x{:02x} ver: 0x{:02x} mfr: 0x{:04x}",
            i.part, i.ver, i.mfr
        );

        Ok(i)
    }

    /// Read a register
    pub fn reg_read(&mut self, reg: Register) -> Result<u8, Error<B::SpiErr, B::PinErr>> {
        let mut d = [0u8];
        self.hal
            .spi_read(&[device::REG_READ_FLAG | reg as u8], &mut d)?;
        Ok(d[0])
    }

    /// Write a register
    pub fn reg_write(
        &mut self,
        reg: Register,
        value: u8,
    ) -> Result<(), Error<B::SpiErr, B::PinErr>> {
        self.hal
            .spi_write(&[device::REG_WRITE_FLAG | reg as u8], &[value])
    }

    /// Update masked bits in a register, returning the new value
    pub fn reg_update(
        &mut self,
        reg: Register,
        mask: u8,
        value: u8,
    ) -> Result<u8, Error<B::SpiErr, B::PinErr>> {
        let existing = self.reg_read(reg)?;
        let updated = (existing & !mask) | (value & mask);
        self.reg_write(reg, updated)?;
        Ok(updated)
    }

    /// Write a frame (PHR followed by PSDU) to the frame buffer
    pub fn frame_write(&mut self, phr: u8, data: &[u8]) -> Result<(), Error<B::SpiErr, B::PinErr>> {
        self.hal.spi_write(&[device::FRAME_WRITE_FLAG, phr], data)
    }

    /// Read from the frame buffer, this returns the PHR, PSDU, then LQI, ED, and RX_STATUS
    pub fn frame_read(&mut self, data: &mut [u8]) -> Result<(), Error<B::SpiErr, B::PinErr>> {
        self.hal.spi_read(&[device::FRAME_READ_FLAG], data)
    }

    /// Write to the frame buffer at the specified address
    pub fn sram_write(&mut self, addr: u8, data: &[u8]) -> Result<(), Error<B::SpiErr, B::PinErr>> {
        self.hal.spi_write(&[device::SRAM_WRITE_FLAG, addr], data)
    }

    /// Read from the frame buffer at the specified address
    pub fn sram_read(
        &mut self,
        addr: u8,
        data: &mut [u8],
    ) -> Result<(), Error<B::SpiErr, B::PinErr>> {
        self.hal.spi_read(&[device::SRAM_READ_FLAG, addr], data)
    }

    /// Fetch the radio channel
    pub fn get_channel(&mut self) -> Result<u8, Error<B::SpiErr, B::PinErr>> {
        self.reg_read(Register::PHY_CC_CCA)
            .map(|v| (v & regs::PHY_CC_CCA_CHANNEL_MASK) >> regs::PHY_CC_CCA_CHANNEL_SHIFT)
    }

    /// Set the IRQ mask, selecting which interrupts are signalled via the IRQ pin
    pub fn set_irq_mask(&mut self, mask: Irqs) -> Result<(), Error<B::SpiErr, B::PinErr>> {
        self.reg_write(Register::IRQ_MASK, mask.bits())
    }

    /// Set the Clear Channel Assessment (CCA) mode
    pub fn set_cca_mode(&mut self, mode: CCAMode) -> Result<(), Error<B::SpiErr, B::PinErr>> {
        let _ = self.reg_update(
            Register::PHY_CC_CCA,
            regs::PHY_CC_CCA_CCA_MODE_MASK,
            (mode as u8) << regs::PHY_CC_CCA_CCA_MODE_SHIFT,
        )?;
        Ok(())
    }

    /// Fetch the Clear Channel Assessment (CCA) mode
    pub fn get_cca_mode(&mut self) -> Result<u8, Error<B::SpiErr, B::PinErr>> {
        self.reg_read(Register::PHY_CC_CCA)
            .map(|v| (v & regs::PHY_CC_CCA_CCA_MODE_MASK) >> regs::PHY_CC_CCA_CCA_MODE_SHIFT)
    }

    /// Set the 802.15.4 short address
    pub fn set_short_address(&mut self, address: u16) -> Result<(), Error<B::SpiErr, B::PinErr>> {
        self.reg_write(Register::SHORT_ADDR_0, (address & 0xFF) as u8)?;
        self.reg_write(Register::SHORT_ADDR_1, (address >> 8) as u8)?;
        Ok(())
    }

    /// Set the 802.15.4 PAN ID
    pub fn set_pan_id(&mut self, pan_id: u16) -> Result<(), Error<B::SpiErr, B::PinErr>> {
        self.reg_write(Register::PAN_ID_0, (pan_id & 0xFF) as u8)?;
        self.reg_write(Register::PAN_ID_1, (pan_id >> 8) as u8)?;
        Ok(())
    }

    /// Set transmit power by writing the PHY_TX_PWR register directly
    /// (PA_BOOST, GC_PA and TX_PWR fields, see datasheet table 7-15 for
    /// recommended values by band and modulation)
    pub fn set_power_raw(&mut self, value: u8) -> Result<(), Error<B::SpiErr, B::PinErr>> {
        self.reg_write(Register::PHY_TX_PWR, value)
    }

    /// Write a TRX command and wait for any state transition to complete
    fn trx_cmd(&mut self, cmd: TrxCmd) -> Result<(), Error<B::SpiErr, B::PinErr>> {
        debug!("TRX command: {:?}", cmd);

        self.reg_write(Register::TRX_STATE, cmd as u8)?;

        for _i in 0..defaults::MAX_SPI_RETRIES {
            if self.trx_status()? != TrxStatus::STATE_TRANSITION_IN_PROGRESS {
                return Ok(());
            }
            self.hal.delay_ms(1);
        }

        Err(Error::MaxRetries)
    }

    /// Read the TRX status
    fn trx_status(&mut self) -> Result<TrxStatus, Error<B::SpiErr, B::PinErr>> {
        let v = self.reg_read(Register::TRX_STATUS)? & regs::TRX_STATUS_TRX_STATUS_MASK;

        TrxStatus::try_from(v).map_err(|v| Error::UnexpectedValue(Register::TRX_STATUS as u8, v))
    }

    /// Enable the PLL and wait for this to lock
    fn enable_pll(&mut self) -> Result<(), Error<B::SpiErr, B::PinErr>> {
        // Send PLL on cmd
        self.trx_cmd(TrxCmd::PLL_ON)?;

        // Await PLL lock, this is polled via IRQ_STATUS which reports
        // masked interrupts when IRQ_MASK_MODE is set
        for _i in 0..defaults::MAX_SPI_RETRIES {
            if self.get_interrupts(true)?.contains(Irqs::PLL_LOCK) {
                return Ok(());
            }
            self.hal.delay_us(100);
        }

        Err(Error::PLLLock)
    }

    /// Fetch the RSSI base value for the current modulation
    fn rssi_base(&mut self) -> Result<i16, Error<B::SpiErr, B::PinErr>> {
        let v = self.reg_read(Register::TRX_CTRL_2)?;

        let oqpsk = v & regs::TRX_CTRL2_BPSK_OQPSK_MASK != 0;
        let sub_mode = v & regs::TRX_CTRL2_SUB_MODE_MASK != 0;
        let rc_shaping = v & regs::TRX_CTRL2_ALT_SPECTRUM_MASK != 0;

        Ok(match (oqpsk, sub_mode && rc_shaping) {
            (false, _) => device::RSSI_BASE_BPSK,
            (true, false) => device::RSSI_BASE_OQPSK,
            (true, true) => device::RSSI_BASE_OQPSK_RC,
        })
    }
}

impl<B> radio::State for At86Rf212<B>
where
    B: Base,
{
    type State = State;
    type Error = Error<B::SpiErr, B::PinErr>;

    /// Set the radio state
    ///
    /// Supports [`State::Idle`], [`State::PllOn`], [`State::RxOn`] and [`State::Sleep`]
    fn set_state(&mut self, state: State) -> Result<(), Self::Error> {
        debug!("Set state: {:?}", state);

        // Convert requested state to commands
        let cmd = match state {
            State::Idle | State::Sleep => TrxCmd::FORCE_TRX_OFF,
            State::PllOn => TrxCmd::PLL_ON,
            State::RxOn => TrxCmd::RX_ON,
            _ => return Err(Error::Unsupported),
        };

        // Wake from sleep if required (registers are not accessible while sleeping)
        if self.sleeping {
            self.hal.slp_tr(false)?;
            self.hal.delay_ms(1);
            self.sleeping = false;
        }

        // Write command
        self.trx_cmd(cmd)?;

        // Enter sleep via SLP_TR from TRX_OFF
        if state == State::Sleep {
            self.hal.slp_tr(true)?;
            self.sleeping = true;
        }

        Ok(())
    }

    /// Fetch the radio state
    fn get_state(&mut self) -> Result<Self::State, Self::Error> {
        if self.sleeping {
            return Ok(State::Sleep);
        }

        let trx_status = self.trx_status()?;
        let state = State::from(trx_status);

        debug!("TRX status: {:?} state: {:?}", trx_status, state);

        Ok(state)
    }
}

impl<B> radio::Busy for At86Rf212<B>
where
    B: Base,
{
    type Error = Error<B::SpiErr, B::PinErr>;

    /// Check whether the radio is currently transmitting, receiving, or changing state
    fn is_busy(&mut self) -> Result<bool, Self::Error> {
        let state = self.get_state()?;

        Ok(matches!(state, State::BusyRx | State::BusyTx | State::Busy))
    }
}

impl<B> radio::Interrupts for At86Rf212<B>
where
    B: Base,
{
    type Irq = Irqs;
    type Error = Error<B::SpiErr, B::PinErr>;

    /// Read pending interrupts, flags are always cleared on read
    fn get_interrupts(&mut self, _clear: bool) -> Result<Self::Irq, Self::Error> {
        let irqs = Irqs::from(self.reg_read(Register::IRQ_STATUS)?);

        if !irqs.is_empty() {
            debug!("IRQs: {:?}", irqs);
        }

        Ok(irqs)
    }
}

impl<B> radio::Channel for At86Rf212<B>
where
    B: Base,
{
    type Channel = u8;
    type Error = Error<B::SpiErr, B::PinErr>;

    /// Set the radio channel
    fn set_channel(&mut self, channel: &u8) -> Result<(), Self::Error> {
        debug!("Set channel: {}", *channel);

        let _ = self.reg_update(
            Register::PHY_CC_CCA,
            regs::PHY_CC_CCA_CHANNEL_MASK,
            *channel << regs::PHY_CC_CCA_CHANNEL_SHIFT,
        )?;
        Ok(())
    }
}

impl<B> radio::Power for At86Rf212<B>
where
    B: Base,
{
    type Error = Error<B::SpiErr, B::PinErr>;

    /// Set the transmit power in dBm
    ///
    /// This uses the recommended settings for the 915MHz band (see
    /// [`device::TX_POWER_915`]) and is limited to between -11 and +10 dBm, use
    /// [`At86Rf212::set_power_raw`] to configure other bands.
    fn set_power(&mut self, power: i8) -> Result<(), Self::Error> {
        let p = power.clamp(device::TX_POWER_MIN, device::TX_POWER_MAX);
        let v = device::TX_POWER_915[(p - device::TX_POWER_MIN) as usize];

        debug!("Set power: {} dBm (PHY_TX_PWR: 0x{:02x})", p, v);

        self.set_power_raw(v)
    }
}

impl<B> radio::Rssi for At86Rf212<B>
where
    B: Base,
{
    type Error = Error<B::SpiErr, B::PinErr>;

    /// Poll for the current RSSI in dBm, the radio must be in a receive state
    fn poll_rssi(&mut self) -> Result<i16, Self::Error> {
        let base = self.rssi_base()?;
        let v = self.reg_read(Register::PHY_RSSI)?;
        let rssi = (v & regs::PHY_RSSI_RSSI_MASK) >> regs::PHY_RSSI_RSSI_SHIFT;

        // P_RF = RSSI_BASE_VAL + 3.1 * RSSI
        Ok(base + (rssi as i16 * 31) / 10)
    }
}

impl<B> DelayNs for At86Rf212<B>
where
    B: Base,
{
    fn delay_ns(&mut self, ns: u32) {
        self.hal.delay_ns(ns)
    }
}

impl<B> radio::Transmit for At86Rf212<B>
where
    B: Base,
{
    type Error = Error<B::SpiErr, B::PinErr>;

    fn start_transmit(&mut self, data: &[u8]) -> Result<(), Self::Error> {
        // Compute frame length (PHR), this includes the FCS if enabled
        let len = match self.auto_crc {
            true => data.len() + device::CRC_LEN,
            false => data.len(),
        };
        if data.is_empty() || len > device::MAX_LENGTH {
            return Err(Error::InvalidLength(data.len()));
        }

        debug!("TX data: {:?}", Hex(data));

        // Disable TRX
        self.set_state(State::Idle)?;

        // Setup and clear IRQs
        self.set_irq_mask(Irqs::TRX_END | Irqs::TRX_UR)?;
        let _ = self.get_interrupts(true)?;

        // Enable the PLL
        self.enable_pll()?;

        // Write data to buffer, where auto-crc is enabled the FCS is inserted
        // by the device in place of the last two octets. These octets must
        // still be written or the device reports a frame buffer underrun.
        let mut frame = [0u8; device::MAX_LENGTH];
        frame[..data.len()].copy_from_slice(data);
        self.frame_write(len as u8, &frame[..len])?;

        debug!("Entering TX state");

        // Set TX mode
        self.trx_cmd(TrxCmd::TX_START)?;

        Ok(())
    }

    fn check_transmit(&mut self) -> Result<bool, Self::Error> {
        // Check for pending interrupts
        if !self.hal.irq()? {
            return Ok(false);
        }

        // Fetch (and clear) interrupt flags
        let irqs = self.get_interrupts(true)?;

        if irqs.contains(Irqs::TRX_UR) {
            warn!("TX frame buffer underrun");
        }

        // TRX_END signals transmit completion
        if irqs.contains(Irqs::TRX_END) {
            debug!("TX complete");
            Ok(true)
        } else {
            Ok(false)
        }
    }
}

impl<B> radio::Receive for At86Rf212<B>
where
    B: Base,
{
    type Error = Error<B::SpiErr, B::PinErr>;
    type Info = BasicInfo;

    fn start_receive(&mut self) -> Result<(), Self::Error> {
        // Set to IDLE
        self.set_state(State::Idle)?;

        // Setup and clear IRQs
        self.set_irq_mask(Irqs::RX_START | Irqs::TRX_END | Irqs::TRX_UR)?;
        let _ = self.get_interrupts(true)?;

        // Enable PLL
        self.enable_pll()?;

        debug!("Entering RX state");

        // Enable RX
        self.trx_cmd(TrxCmd::RX_ON)?;

        Ok(())
    }

    fn check_receive(&mut self, _restart: bool) -> Result<bool, Self::Error> {
        // Check for pending interrupts
        if !self.hal.irq()? {
            return Ok(false);
        }

        // Fetch (and clear) interrupt flags
        let irqs = self.get_interrupts(true)?;

        if irqs.contains(Irqs::TRX_UR) {
            warn!("RX frame buffer access violation");
        }

        // TRX_END signals receive completion
        if irqs.contains(Irqs::TRX_END) {
            debug!("RX complete");
            Ok(true)
        } else {
            Ok(false)
        }
    }

    fn get_received(&mut self, buff: &mut [u8]) -> Result<(usize, Self::Info), Self::Error> {
        // Read the PHR to determine the PSDU length, this uses SRAM access
        // to preserve dynamic frame buffer protection for the following read
        let mut phr = [0u8; 1];
        self.sram_read(0, &mut phr)?;
        let len = (phr[0] & 0x7F) as usize;

        // Compute returned length, the FCS is removed if auto-crc is enabled
        let n = match self.auto_crc {
            true if len < device::CRC_LEN => return Err(Error::InvalidLength(len)),
            true => len - device::CRC_LEN,
            false => len,
        };
        if n > buff.len() {
            return Err(Error::InvalidLength(n));
        }

        // Read the frame, this contains the PHR, PSDU, LQI, ED and RX_STATUS
        let mut frame =
            [0u8; device::LEN_FIELD_LEN + device::MAX_LENGTH + device::FRAME_RX_OVERHEAD];
        let frame = &mut frame[..device::LEN_FIELD_LEN + len + device::FRAME_RX_OVERHEAD];
        self.frame_read(frame)?;

        let psdu = &frame[device::LEN_FIELD_LEN..][..len];
        let (lqi, ed, rx_status) = (
            frame[device::LEN_FIELD_LEN + len],
            frame[device::LEN_FIELD_LEN + len + 1],
            frame[device::LEN_FIELD_LEN + len + 2],
        );

        debug!(
            "RX data: {:?} lqi: {} ed: {} status: 0x{:02x}",
            Hex(psdu),
            lqi,
            ed,
            rx_status
        );

        // Check the FCS is valid
        if self.auto_crc && rx_status & regs::PHY_RSSI_RX_CRC_VALID_MASK == 0 {
            warn!("RX CRC invalid");
            return Err(Error::Crc);
        }

        // Compute RSSI from energy detect value
        // P_RF = RSSI_BASE_VAL + 1.03 * ED_LEVEL
        let info = if ed <= device::ED_LEVEL_MAX {
            let base = self.rssi_base()?;
            BasicInfo::new(base + (ed as i16 * 103) / 100, lqi as u16)
        } else {
            BasicInfo::default()
        };

        // Copy out received data
        buff[..n].copy_from_slice(&psdu[..n]);

        Ok((n, info))
    }
}
