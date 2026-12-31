//! AT86RF212 Radio Driver
//! Device Definitions
//!
// Copyright 2018-2026 Ryan Kurte

#![allow(non_camel_case_types)]

// SPI control flags
pub const REG_WRITE_FLAG: u8 = 0xC0;
pub const REG_READ_FLAG: u8 = 0x80;
pub const FRAME_WRITE_FLAG: u8 = 0x60;
pub const FRAME_READ_FLAG: u8 = 0x20;
pub const SRAM_WRITE_FLAG: u8 = 0x40;
pub const SRAM_READ_FLAG: u8 = 0x00;

// Device pub constants

/// Maximum packet length
pub const MAX_LENGTH: usize = 127;
/// Length of the PDSU length field
pub const LEN_FIELD_LEN: usize = 1;
/// Length of the CRC field
pub const CRC_LEN: usize = 2;
/// Number of additional bytes read from frame buffer on RX
pub const FRAME_RX_OVERHEAD: usize = 3;

// TRX commands
#[derive(Copy, Clone, Debug, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum TrxCmd {
    NOP = 0x00,           // No-op for reading SPI status (configurable)
    TX_START = 0x02,      // Start TX
    FORCE_TRX_OFF = 0x03, // Force disable TRX module
    FORCE_PLL_ON = 0x04,  // Force enable PLL
    RX_ON = 0x06,         // Enable RX
    TRX_OFF = 0x08,       // Disable TRX module
    PLL_ON = 0x09,        // Enable PLL
    RX_AACK_ON = 0x16,    // Enable RX with Auto-Ack
    TX_ARET_ON = 0x19,    // Enable TX with Auto-Retry
    SLEEP = 0x0F,         // Switch to sleep mode
}

// TRX status
#[derive(Copy, Clone, Debug, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum TrxStatus {
    P_ON = 0x00,               // pub constant P_ON for sub-register @ref SR_TRX_STATUS
    BUSY_RX = 0x01,            // Busy receiving
    BUSY_TX = 0x02,            // Busy transmitting
    RX_ON = 0x06,              // Receive mode
    TRX_OFF = 0x08,            // TRX module disabled
    PLL_ON = 0x09,             // PLL enabled
    TRX_SLEEP = 0x0F,          // TRX module sleeping
    BUSY_RX_AACK = 0x11,       // RX busy (auto-ack)
    BUSY_TX_ARET = 0x12,       // TX busy (auto-retry)
    RX_AACK_ON = 0x16,         // RX on (auto-ack)
    TX_ARET_ON = 0x19,         // TX on (auto-retry)
    RX_ON_NOCLK = 0x1C,        // RX on but no clock enabled
    RX_AACK_ON_NOCLK = 0x1D,   // RX on (auto-ack) but no clock enabled
    BUSY_RX_AACK_NOCLK = 0x1E, // RX busy (auto-ack) but no clock enabled
    STATE_TRANSITION_IN_PROGRESS = 0x1F, // Currently changing states
}

// TRAC Status (Advanced mode)
#[derive(Copy, Clone, Debug, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum TrxTracStatus {
    TRAC_SUCCESS = 0,                // AACK or ARET successful
    TRAC_SUCCESS_DATA_PENDING = 1,   // ARET ACK frame received with pending flag set
    TRAC_SUCCESS_WAIT_FOR_ACK = 2,   // AACK ACK frame will be sent in nexta vailable slot
    TRAC_CHANNEL_ACCESS_FAILURE = 3, // Error accessing channel
    TRAC_NO_ACK = 5,                 // NO ack received
    TRAC_INVALID = 7,                // Invalid state
}

// TAL states
#[derive(Copy, Clone, Debug, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum TALStates {
    TAL_IDLE = 0,
    TAL_TX_AUTO = 1,
    TAL_TX_END = 2,
}

// CCA Mode
#[derive(Copy, Clone, Debug, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum CCAMode {
    CCA_MODE_CS_OR_ENERGY = 0,  // Carrier sense OR energy above threshold
    CCA_MODE_ENERGY = 1,        // Energy above threshold
    CCA_MODE_CS = 2,            // Carrier sense
    CCA_MODE_CS_AND_ENERGY = 3, // Carrier sense AND energy above threshold
}

// Modulation mode
#[derive(Copy, Clone, Debug, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Modulation {
    MODULATION_BPSK = 0,  // BPSK modulation
    MODULATION_OQPSK = 2, // OQPSK modulation
}

// OQPSK Data Rate
#[derive(Copy, Clone, Debug, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum OqpskDataRate {
    OQPSK_DATA_RATE_0_100K_1_250K = 0, // Data rate where SUB_MODE 0 100K, 1 250K
    OQPSK_DATA_RATE_0_200K_1_500K = 1, // Data rate where SUB_MODE 0 200K, 1 500K
    OQPSK_DATA_RATE_0_400K_1_1000K = 2, // Data rate where SUB_MODE 0 400K, 1 1000K
    OQPSK_DATA_RATE_0_NA_1_500K = 3,   // Data rate where SUB_MODE 0 NA, 1 500K
}

bitflags::bitflags! {
    /// IRQ flags, used for both the IRQ_MASK and IRQ_STATUS registers
    #[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
    pub struct Irqs: u8 {
        /// Supply voltage below programmed threshold
        const BAT_LOW       = 0b1000_0000;
        /// Frame buffer access violation
        const TRX_UR        = 0b0100_0000;
        /// Address match
        const AMI           = 0b0010_0000;
        /// Awake end, or CCA / ED measurement complete
        const CCA_ED_DONE   = 0b0001_0000;
        /// Completion of frame RX / TX
        const TRX_END       = 0b0000_1000;
        /// Start of PSDU reception
        const RX_START      = 0b0000_0100;
        /// PLL unlock
        const PLL_UNLOCK    = 0b0000_0010;
        /// PLL lock
        const PLL_LOCK      = 0b0000_0001;
    }
}

// bitflags types can't derive defmt::Format, so format the raw bits
#[cfg(feature = "defmt")]
impl defmt::Format for Irqs {
    fn format(&self, f: defmt::Formatter) {
        defmt::write!(f, "Irqs({=u8:#04x})", self.bits())
    }
}

impl From<u8> for Irqs {
    fn from(v: u8) -> Self {
        Self::from_bits_truncate(v)
    }
}

impl From<Irqs> for u8 {
    fn from(v: Irqs) -> u8 {
        v.bits()
    }
}

/// Radio state, abstracted from [`TrxStatus`] for use with [`radio::State`]
#[derive(Copy, Clone, Debug, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum State {
    /// Powered on, not yet initialised
    Init,
    /// Idle, TRX and PLL disabled (TRX_OFF)
    Idle,
    /// PLL enabled, ready for TX
    PllOn,
    /// Transmitting
    BusyTx,
    /// Listening for packets
    RxOn,
    /// Receiving
    BusyRx,
    /// Sleeping, registers are not accessible
    Sleep,
    /// State transition in progress
    Busy,
}

impl radio::RadioState for State {
    fn idle() -> Self {
        State::Idle
    }

    fn sleep() -> Self {
        State::Sleep
    }
}

impl From<TrxStatus> for State {
    fn from(s: TrxStatus) -> Self {
        use TrxStatus::*;

        match s {
            P_ON => State::Init,
            BUSY_RX | BUSY_RX_AACK | BUSY_RX_AACK_NOCLK => State::BusyRx,
            BUSY_TX | BUSY_TX_ARET => State::BusyTx,
            RX_ON | RX_AACK_ON | RX_ON_NOCLK | RX_AACK_ON_NOCLK => State::RxOn,
            TRX_OFF => State::Idle,
            PLL_ON | TX_ARET_ON => State::PllOn,
            TRX_SLEEP => State::Sleep,
            STATE_TRANSITION_IN_PROGRESS => State::Busy,
        }
    }
}

impl TryFrom<u8> for TrxStatus {
    type Error = u8;

    fn try_from(v: u8) -> Result<Self, Self::Error> {
        use TrxStatus::*;

        let s = match v {
            0x00 => P_ON,
            0x01 => BUSY_RX,
            0x02 => BUSY_TX,
            0x06 => RX_ON,
            0x08 => TRX_OFF,
            0x09 => PLL_ON,
            0x0F => TRX_SLEEP,
            0x11 => BUSY_RX_AACK,
            0x12 => BUSY_TX_ARET,
            0x16 => RX_AACK_ON,
            0x19 => TX_ARET_ON,
            0x1C => RX_ON_NOCLK,
            0x1D => RX_AACK_ON_NOCLK,
            0x1E => BUSY_RX_AACK_NOCLK,
            0x1F => STATE_TRANSITION_IN_PROGRESS,
            _ => return Err(v),
        };

        Ok(s)
    }
}

/// Recommended mapping of TX power to PHY_TX_PWR for the 915MHz band
/// (BPSK-40, OQPSK-SIN-{250,500,1000}), from -11dBm to +10dBm in 1dB steps.
///
/// See datasheet table 7-15. Note the higher power settings are not
/// recommended for all OQPSK modes.
pub const TX_POWER_915: [u8; 22] = [
    0x0d, 0x0c, 0x0b, 0x0a, 0x09, 0x08, 0x07, 0x06, 0x05, 0x04, 0x25, 0x24, 0x23, 0x22, 0x42, 0x85,
    0x84, 0x83, 0x82, 0x81, 0xa1, 0xe1,
];

/// Minimum TX power supported by [`TX_POWER_915`] in dBm
pub const TX_POWER_MIN: i8 = -11;
/// Maximum TX power supported by [`TX_POWER_915`] in dBm
pub const TX_POWER_MAX: i8 = 10;

/// RSSI base value for BPSK modes in dBm (datasheet table 6-25)
pub const RSSI_BASE_BPSK: i16 = -100;
/// RSSI base value for OQPSK modes with sine shaping in dBm (datasheet table 6-25)
pub const RSSI_BASE_OQPSK: i16 = -98;
/// RSSI base value for OQPSK modes with raised cosine shaping in dBm (datasheet table 6-25)
pub const RSSI_BASE_OQPSK_RC: i16 = -97;

/// Maximum valid PHY_ED_LEVEL value
pub const ED_LEVEL_MAX: u8 = 84;

/// AT86RF212 part number
pub const PART_NUM: u8 = 0x07;

#[derive(Copy, Clone, Debug, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ClkmRate {
    CLKM_RATE_NONE = 0x00,
    CLKM_RATE_1MHZ = 0x01,
    CLKM_RATE_2MHZ = 0x02,
    CLKM_RATE_4MHZ = 0x03,
    CLKM_RATE_8MHZ = 0x04,
    CLKM_RATE_16MHZ = 0x05,
    CLKM_RATE_250KHZ = 0x06,
    CLKM_RATE_802_15_4_SYMBOL_RATE = 0x07,
}

pub mod defaults {
    use super::CCAMode;

    pub const CHANNEL: u8 = 1;
    pub const CCA_MODE: CCAMode = CCAMode::CCA_MODE_ENERGY;
    pub const MINBE: u8 = 3;
    pub const MAXBE: u8 = 5;
    pub const MAX_CSMA_BACKOFFS: u8 = 4;
    pub const PLL_LOCK_RETRIES: u8 = 10;
    pub const STATE_CHANGE_RETRIES: u8 = 10;
    pub const MAX_SPI_RETRIES: usize = 10;
}
