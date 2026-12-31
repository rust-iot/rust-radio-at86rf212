//! AT86RF212 Radio Driver
//! Unit tests against mock SPI / pin implementations
//
// Copyright 2018-2026 Ryan Kurte

use embedded_hal_mock::eh1::delay::NoopDelay;
use embedded_hal_mock::eh1::digital::{
    Mock as PinMock, State as PinState, Transaction as PinTransaction,
};
use embedded_hal_mock::eh1::spi::{Mock as SpiMock, Transaction as SpiTransaction};

use radio::{BasicInfo, Busy, Channel, Interrupts, Power, Receive, Rssi, State as _, Transmit};

use radio_at86rf212::device::{Irqs, State};
use radio_at86rf212::prelude::*;
use radio_at86rf212::{Info, Register};

type Radio = At86Rf212<Io<SpiMock<u8>, PinMock, PinMock, PinMock, NoopDelay>>;

/// Mock peripherals, cloned into the radio under test
struct Mocks {
    spi: SpiMock<u8>,
    rst: PinMock,
    slp_tr: PinMock,
    irq: PinMock,
}

impl Mocks {
    fn new(spi: &[SpiTransaction<u8>], rst: &[PinTransaction], slp_tr: &[PinTransaction]) -> Self {
        Self {
            spi: SpiMock::new(spi),
            rst: PinMock::new(rst),
            slp_tr: PinMock::new(slp_tr),
            irq: PinMock::new(&[]),
        }
    }

    fn io(&self) -> Io<SpiMock<u8>, PinMock, PinMock, PinMock, NoopDelay> {
        Io {
            spi: self.spi.clone(),
            rst: self.rst.clone(),
            slp_tr: self.slp_tr.clone(),
            irq: self.irq.clone(),
            delay: NoopDelay::new(),
        }
    }

    /// Check all expectations so far have been met, leaving the mocks ready for more
    fn checkpoint(&mut self) {
        self.spi.update_expectations(&[]);
        self.rst.update_expectations(&[]);
        self.slp_tr.update_expectations(&[]);
        self.irq.update_expectations(&[]);
    }

    /// Check all expectations have been met at the end of a test
    fn done(&mut self) {
        self.spi.done();
        self.rst.done();
        self.slp_tr.done();
        self.irq.done();
    }
}

/// SPI transactions for a register read
fn reg_read(reg: Register, value: u8) -> Vec<SpiTransaction<u8>> {
    vec![
        SpiTransaction::transaction_start(),
        SpiTransaction::write_vec(vec![0x80 | reg as u8]),
        SpiTransaction::transfer_in_place(vec![0x00], vec![value]),
        SpiTransaction::transaction_end(),
    ]
}

/// SPI transactions for a register write
fn reg_write(reg: Register, value: u8) -> Vec<SpiTransaction<u8>> {
    vec![
        SpiTransaction::transaction_start(),
        SpiTransaction::write_vec(vec![0xC0 | reg as u8]),
        SpiTransaction::write_vec(vec![value]),
        SpiTransaction::transaction_end(),
    ]
}

/// SPI transactions for a register update
fn reg_update(reg: Register, existing: u8, updated: u8) -> Vec<SpiTransaction<u8>> {
    [reg_read(reg, existing), reg_write(reg, updated)].concat()
}

/// SPI transactions for a TRX command followed by a status poll
fn trx_cmd(cmd: u8, status: u8) -> Vec<SpiTransaction<u8>> {
    [
        reg_write(Register::TRX_STATE, cmd),
        reg_read(Register::TRX_STATUS, status),
    ]
    .concat()
}

/// SPI transactions for forcing the radio to idle (FORCE_TRX_OFF -> TRX_OFF)
fn idle() -> Vec<SpiTransaction<u8>> {
    trx_cmd(0x03, 0x08)
}

/// SPI transactions for device initialisation, up to the part number check
fn init_start(part: u8) -> Vec<SpiTransaction<u8>> {
    reg_read(Register::PART_NUM, part)
}

/// SPI transactions for complete device initialisation with default configuration
fn init() -> Vec<SpiTransaction<u8>> {
    [
        init_start(0x07),
        idle(),
        // DVDD_OK
        reg_read(Register::VREG_CTRL, 0x04),
        // Channel 1
        reg_update(Register::PHY_CC_CCA, 0x25, 0x21),
        // CCA mode 1
        reg_update(Register::PHY_CC_CCA, 0x01, 0x21),
        // MINBE = 3, MAXBE = 5
        reg_write(Register::CSMA_BE, 0x53),
        // Max CSMA backoffs = 4
        reg_update(Register::XAH_CTRL_0, 0x30, 0x38),
        // Promiscuous mode
        reg_update(Register::XAH_CTRL_1, 0x00, 0x02),
        // Auto CRC, IRQ mask mode
        reg_update(Register::TRX_CTRL_1, 0x00, 0x22),
        // RX safe mode
        reg_update(Register::TRX_CTRL_2, 0x24, 0xA4),
        // Interrupts disabled
        reg_write(Register::IRQ_MASK, 0x00),
    ]
    .concat()
}

/// Pin transactions for device reset
fn reset_pins() -> (Vec<PinTransaction>, Vec<PinTransaction>) {
    (
        vec![
            PinTransaction::set(PinState::Low),
            PinTransaction::set(PinState::High),
        ],
        vec![PinTransaction::set(PinState::Low)],
    )
}

/// Create an initialised radio with mocks ready for further expectations
fn setup(config: Config) -> (Radio, Mocks) {
    let (rst, slp_tr) = reset_pins();

    let mut spi = init();
    if !config.auto_crc {
        // TRX_CTRL_1 write differs with auto CRC disabled
        let i = spi
            .iter()
            .position(|t| *t == SpiTransaction::write_vec(vec![0x22]))
            .unwrap();
        spi[i] = SpiTransaction::write_vec(vec![0x02]);
    }

    let mut mocks = Mocks::new(&spi, &rst, &slp_tr);
    let radio = At86Rf212::new(mocks.io(), config).expect("radio init failed");
    mocks.checkpoint();

    (radio, mocks)
}

#[test]
fn init_ok() {
    let (mut radio, mut mocks) = setup(Config::default());

    mocks.spi.update_expectations(
        &[
            reg_read(Register::PART_NUM, 0x07),
            reg_read(Register::VERSION_NUM, 0x01),
            reg_read(Register::MAN_ID_0, 0x1F),
            reg_read(Register::MAN_ID_1, 0x00),
        ]
        .concat(),
    );

    assert_eq!(
        radio.info().unwrap(),
        Info {
            part: 0x07,
            ver: 0x01,
            mfr: 0x001F
        }
    );

    mocks.done();
}

#[test]
fn init_invalid_part() {
    let (rst, slp_tr) = reset_pins();
    let mut mocks = Mocks::new(&init_start(0x03), &rst, &slp_tr);

    let r = At86Rf212::new(mocks.io(), Config::default());
    assert!(matches!(r, Err(Error::InvalidPart(0x03))));

    mocks.done();
}

#[test]
fn init_digital_voltage() {
    let (rst, slp_tr) = reset_pins();
    let spi = [
        init_start(0x07),
        trx_cmd(0x03, 0x08),
        reg_read(Register::VREG_CTRL, 0x00),
    ]
    .concat();
    let mut mocks = Mocks::new(&spi, &rst, &slp_tr);

    let r = At86Rf212::new(mocks.io(), Config::default());
    assert!(matches!(r, Err(Error::DigitalVoltage)));

    mocks.done();
}

#[test]
fn registers() {
    let (mut radio, mut mocks) = setup(Config::default());

    mocks.spi.update_expectations(
        &[
            reg_read(Register::PHY_TX_PWR, 0x60),
            reg_write(Register::SHORT_ADDR_0, 0xAB),
            reg_update(Register::XAH_CTRL_0, 0xF1, 0xF5),
        ]
        .concat(),
    );

    assert_eq!(radio.reg_read(Register::PHY_TX_PWR).unwrap(), 0x60);
    radio.reg_write(Register::SHORT_ADDR_0, 0xAB).unwrap();
    assert_eq!(
        radio.reg_update(Register::XAH_CTRL_0, 0x0E, 0x04).unwrap(),
        0xF5
    );

    mocks.done();
}

#[test]
fn channel() {
    let (mut radio, mut mocks) = setup(Config::default());

    mocks.spi.update_expectations(
        &[
            // Channel bits are replaced, CCA mode is preserved
            reg_update(Register::PHY_CC_CCA, 0x21, 0x2A),
            reg_read(Register::PHY_CC_CCA, 0x2A),
        ]
        .concat(),
    );

    radio.set_channel(&10).unwrap();
    assert_eq!(radio.get_channel().unwrap(), 10);

    mocks.done();
}

#[test]
fn state() {
    let (mut radio, mut mocks) = setup(Config::default());

    mocks.spi.update_expectations(
        &[
            // RX_ON command, transition in progress then complete
            reg_write(Register::TRX_STATE, 0x06),
            reg_read(Register::TRX_STATUS, 0x1F),
            reg_read(Register::TRX_STATUS, 0x06),
            // State reads use TRX_STATUS, upper bits are masked
            reg_read(Register::TRX_STATUS, 0xC6),
            reg_read(Register::TRX_STATUS, 0x08),
            reg_read(Register::TRX_STATUS, 0x09),
            reg_read(Register::TRX_STATUS, 0x00),
            // Busy checks
            reg_read(Register::TRX_STATUS, 0x01),
            reg_read(Register::TRX_STATUS, 0x02),
            reg_read(Register::TRX_STATUS, 0x06),
        ]
        .concat(),
    );

    radio.set_state(State::RxOn).unwrap();
    assert_eq!(radio.get_state().unwrap(), State::RxOn);
    assert_eq!(radio.get_state().unwrap(), State::Idle);
    assert_eq!(radio.get_state().unwrap(), State::PllOn);
    assert_eq!(radio.get_state().unwrap(), State::Init);

    assert!(radio.is_busy().unwrap());
    assert!(radio.is_busy().unwrap());
    assert!(!radio.is_busy().unwrap());

    // Busy states can not be requested
    assert!(matches!(
        radio.set_state(State::BusyTx),
        Err(Error::Unsupported)
    ));

    mocks.done();
}

#[test]
fn sleep_and_wake() {
    let (mut radio, mut mocks) = setup(Config::default());

    // Sleep goes via TRX_OFF then asserts SLP_TR
    mocks.spi.update_expectations(&trx_cmd(0x03, 0x08));
    mocks
        .slp_tr
        .update_expectations(&[PinTransaction::set(PinState::High)]);

    radio.set_state(State::Sleep).unwrap();

    // No register access while sleeping
    assert_eq!(radio.get_state().unwrap(), State::Sleep);
    mocks.checkpoint();

    // Waking deasserts SLP_TR prior to issuing commands
    mocks.spi.update_expectations(&trx_cmd(0x03, 0x08));
    mocks
        .slp_tr
        .update_expectations(&[PinTransaction::set(PinState::Low)]);

    radio.set_state(State::Idle).unwrap();

    mocks.done();
}

#[test]
fn power() {
    let (mut radio, mut mocks) = setup(Config::default());

    mocks.spi.update_expectations(
        &[
            reg_write(Register::PHY_TX_PWR, 0x24),
            reg_write(Register::PHY_TX_PWR, 0xE1),
            reg_write(Register::PHY_TX_PWR, 0x0D),
            // Out of range values are clamped
            reg_write(Register::PHY_TX_PWR, 0xE1),
            reg_write(Register::PHY_TX_PWR, 0x0D),
        ]
        .concat(),
    );

    radio.set_power(0).unwrap();
    radio.set_power(10).unwrap();
    radio.set_power(-11).unwrap();
    radio.set_power(20).unwrap();
    radio.set_power(-30).unwrap();

    mocks.done();
}

#[test]
fn rssi() {
    let (mut radio, mut mocks) = setup(Config::default());

    mocks.spi.update_expectations(
        &[
            // BPSK, RSSI = 10 (upper bits are CRC valid and random value)
            reg_read(Register::TRX_CTRL_2, 0xA4),
            reg_read(Register::PHY_RSSI, 0xEA),
            // OQPSK, RSSI = 0
            reg_read(Register::TRX_CTRL_2, 0xAC),
            reg_read(Register::PHY_RSSI, 0x00),
            // OQPSK with RC shaping, RSSI = 28
            reg_read(Register::TRX_CTRL_2, 0xBC),
            reg_read(Register::PHY_RSSI, 0x1C),
        ]
        .concat(),
    );

    assert_eq!(radio.poll_rssi().unwrap(), -69);
    assert_eq!(radio.poll_rssi().unwrap(), -98);
    assert_eq!(radio.poll_rssi().unwrap(), -97 + 86);

    mocks.done();
}

#[test]
fn interrupts() {
    let (mut radio, mut mocks) = setup(Config::default());

    mocks
        .spi
        .update_expectations(&reg_read(Register::IRQ_STATUS, 0x09));

    assert_eq!(
        radio.get_interrupts(true).unwrap(),
        Irqs::TRX_END | Irqs::PLL_LOCK
    );

    mocks.done();
}

#[test]
fn transmit() {
    let (mut radio, mut mocks) = setup(Config::default());

    let data = [0x11, 0x22, 0x33];

    mocks.spi.update_expectations(
        &[
            idle(),
            // Enable TRX_END and TRX_UR, clear pending
            reg_write(Register::IRQ_MASK, 0x48),
            reg_read(Register::IRQ_STATUS, 0x10),
            // PLL_ON, wait for lock
            trx_cmd(0x09, 0x09),
            reg_read(Register::IRQ_STATUS, 0x00),
            reg_read(Register::IRQ_STATUS, 0x01),
            // Frame write, PHR includes the FCS, written as placeholder octets
            vec![
                SpiTransaction::transaction_start(),
                SpiTransaction::write_vec(vec![0x60, 0x05]),
                SpiTransaction::write_vec([&data[..], &[0, 0]].concat()),
                SpiTransaction::transaction_end(),
            ],
            // TX_START -> BUSY_TX
            trx_cmd(0x02, 0x02),
            // Completion check
            reg_read(Register::IRQ_STATUS, 0x08),
        ]
        .concat(),
    );
    mocks.irq.update_expectations(&[
        PinTransaction::get(PinState::Low),
        PinTransaction::get(PinState::High),
    ]);

    radio.start_transmit(&data).unwrap();

    // IRQ_STATUS is only read once the IRQ pin is asserted
    assert!(!radio.check_transmit().unwrap());
    assert!(radio.check_transmit().unwrap());

    mocks.done();
}

#[test]
fn transmit_no_auto_crc() {
    let (mut radio, mut mocks) = setup(Config {
        auto_crc: false,
        ..Default::default()
    });

    let data = [0x11, 0x22, 0x33, 0xAA, 0xBB];

    mocks.spi.update_expectations(
        &[
            idle(),
            reg_write(Register::IRQ_MASK, 0x48),
            reg_read(Register::IRQ_STATUS, 0x00),
            trx_cmd(0x09, 0x09),
            reg_read(Register::IRQ_STATUS, 0x01),
            // Frame write, PHR matches the provided data
            vec![
                SpiTransaction::transaction_start(),
                SpiTransaction::write_vec(vec![0x60, 0x05]),
                SpiTransaction::write_vec(data.to_vec()),
                SpiTransaction::transaction_end(),
            ],
            trx_cmd(0x02, 0x02),
        ]
        .concat(),
    );

    radio.start_transmit(&data).unwrap();

    mocks.done();
}

#[test]
fn transmit_invalid_length() {
    let (mut radio, mut mocks) = setup(Config::default());

    // 125 bytes + FCS is the largest possible frame
    assert!(matches!(
        radio.start_transmit(&[0u8; 126]),
        Err(Error::InvalidLength(126))
    ));
    assert!(matches!(
        radio.start_transmit(&[]),
        Err(Error::InvalidLength(0))
    ));

    mocks.done();
}

#[test]
fn transmit_pll_lock_failure() {
    let (mut radio, mut mocks) = setup(Config::default());

    mocks.spi.update_expectations(
        &[
            idle(),
            reg_write(Register::IRQ_MASK, 0x48),
            reg_read(Register::IRQ_STATUS, 0x00),
            trx_cmd(0x09, 0x09),
            // PLL lock never reported
            (0..10)
                .flat_map(|_| reg_read(Register::IRQ_STATUS, 0x00))
                .collect(),
        ]
        .concat(),
    );

    assert!(matches!(radio.start_transmit(&[0x11]), Err(Error::PLLLock)));

    mocks.done();
}

/// SPI transactions for reading a received frame
fn frame_read(psdu: &[u8], lqi: u8, ed: u8, rx_status: u8) -> Vec<SpiTransaction<u8>> {
    let phr = psdu.len() as u8;

    let mut frame = vec![phr];
    frame.extend_from_slice(psdu);
    frame.extend_from_slice(&[lqi, ed, rx_status]);

    vec![
        // PHR via SRAM read
        SpiTransaction::transaction_start(),
        SpiTransaction::write_vec(vec![0x00, 0x00]),
        SpiTransaction::transfer_in_place(vec![0x00], vec![phr]),
        SpiTransaction::transaction_end(),
        // Frame read
        SpiTransaction::transaction_start(),
        SpiTransaction::write_vec(vec![0x20]),
        SpiTransaction::transfer_in_place(vec![0x00; frame.len()], frame),
        SpiTransaction::transaction_end(),
    ]
}

#[test]
fn receive() {
    let (mut radio, mut mocks) = setup(Config::default());

    mocks.spi.update_expectations(
        &[
            idle(),
            // Enable RX_START, TRX_END and TRX_UR, clear pending
            reg_write(Register::IRQ_MASK, 0x4C),
            reg_read(Register::IRQ_STATUS, 0x00),
            // PLL_ON, wait for lock
            trx_cmd(0x09, 0x09),
            reg_read(Register::IRQ_STATUS, 0x01),
            // RX_ON
            trx_cmd(0x06, 0x06),
            // RX_START only, then TRX_END
            reg_read(Register::IRQ_STATUS, 0x04),
            reg_read(Register::IRQ_STATUS, 0x08),
            // Frame with FCS, LQI = 200, ED = 40, CRC valid
            frame_read(&[0x11, 0x22, 0x33, 0xAA, 0xBB], 200, 40, 0x80),
            reg_read(Register::TRX_CTRL_2, 0xA4),
        ]
        .concat(),
    );
    mocks.irq.update_expectations(&[
        PinTransaction::get(PinState::Low),
        PinTransaction::get(PinState::High),
        PinTransaction::get(PinState::High),
    ]);

    radio.start_receive().unwrap();

    assert!(!radio.check_receive(false).unwrap());
    assert!(!radio.check_receive(false).unwrap());
    assert!(radio.check_receive(false).unwrap());

    // Received length excludes the PHR and FCS
    let mut buff = [0u8; 127];
    let (n, info) = radio.get_received(&mut buff).unwrap();
    assert_eq!(&buff[..n], &[0x11, 0x22, 0x33]);
    assert_eq!(info, BasicInfo::new(-100 + 41, 200));

    mocks.done();
}

#[test]
fn receive_no_auto_crc() {
    let (mut radio, mut mocks) = setup(Config {
        auto_crc: false,
        ..Default::default()
    });

    mocks.spi.update_expectations(
        &[
            // CRC flag is not checked, ED is out of range
            frame_read(&[0x11, 0x22, 0x33, 0xAA, 0xBB], 10, 0xFF, 0x00),
        ]
        .concat(),
    );

    // Received data includes the FCS
    let mut buff = [0u8; 127];
    let (n, info) = radio.get_received(&mut buff).unwrap();
    assert_eq!(&buff[..n], &[0x11, 0x22, 0x33, 0xAA, 0xBB]);
    assert_eq!(info, BasicInfo::default());

    mocks.done();
}

#[test]
fn receive_invalid_crc() {
    let (mut radio, mut mocks) = setup(Config::default());

    mocks
        .spi
        .update_expectations(&frame_read(&[0x11, 0x22, 0x33, 0xAA, 0xBB], 200, 40, 0x00));

    let mut buff = [0u8; 127];
    assert!(matches!(radio.get_received(&mut buff), Err(Error::Crc)));

    mocks.done();
}

#[test]
fn receive_invalid_length() {
    let (mut radio, mut mocks) = setup(Config::default());

    let phr = |v: u8| {
        vec![
            SpiTransaction::transaction_start(),
            SpiTransaction::write_vec(vec![0x00, 0x00]),
            SpiTransaction::transfer_in_place(vec![0x00], vec![v]),
            SpiTransaction::transaction_end(),
        ]
    };

    mocks.spi.update_expectations(&[phr(10), phr(1)].concat());

    // Frame exceeds the provided buffer
    let mut buff = [0u8; 4];
    assert!(matches!(
        radio.get_received(&mut buff),
        Err(Error::InvalidLength(8))
    ));

    // Frame is too short to contain an FCS
    assert!(matches!(
        radio.get_received(&mut buff),
        Err(Error::InvalidLength(1))
    ));

    mocks.done();
}
