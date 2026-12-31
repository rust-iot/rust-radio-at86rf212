//! AT86RF212 Radio Driver
//! Hardware-in-the-loop integration testing
//!
//! This requires a pair of radios connected as described by the test
//! configuration file (see `configs/pi-ci-at86rf212.toml`), and tests are
//! ignored by default. Run with `cargo test -- --ignored`.
//
// Copyright 2018-2026 Ryan Kurte

use std::collections::HashMap;
use std::sync::{Mutex, MutexGuard};
use std::thread;
use std::time::Duration;

use driver_pal::hal::{DeviceConfig, HalDelay, HalInputPin, HalInst, HalOutputPin, HalSpi};

use radio::{Channel, Receive, ReceiveInfo, State as _, Transmit};

use radio_at86rf212::Register;
use radio_at86rf212::device::{self, defaults};
use radio_at86rf212::prelude::*;

type Radio = At86Rf212<Io<HalSpi, HalOutputPin, HalOutputPin, HalInputPin, HalDelay>>;

/// Atmel JEDEC manufacturer ID
const MANUFACTURER_ID: u16 = 0x001f;

/// Tests share the same pair of radios so must not run concurrently
static RADIO_LOCK: Mutex<()> = Mutex::new(());

fn lock_radios() -> MutexGuard<'static, ()> {
    // A failed test poisons the lock, this does not matter for following tests
    RADIO_LOCK.lock().unwrap_or_else(|e| e.into_inner())
}

fn load_radio(device_config: &DeviceConfig) -> Radio {
    let HalInst { base: _, spi, pins } =
        HalInst::load(device_config).expect("error connecting to HAL");

    let io = Io {
        spi,
        rst: pins.reset,
        slp_tr: pins.led0,
        irq: pins.ready,
        delay: HalDelay {},
    };

    At86Rf212::new(io, Config::default()).expect("error creating radio")
}

/// Load (and reset) both radios
fn load_radios() -> [Radio; 2] {
    // Fetch configuration file name
    let config_file = match std::env::var("AT86RF212_TEST_CONFIG") {
        Ok(v) => v,
        Err(_e) => "configs/pi-ci-at86rf212.toml".to_owned(),
    };

    println!("Using configuration file: {}", config_file);

    // Load configurations from file
    let config_data = std::fs::read_to_string(&config_file).expect("error reading test config");
    let configs: HashMap<String, DeviceConfig> =
        toml::from_str(&config_data).expect("error parsing test config");

    let config0 = configs.get("radio-0").expect("Missing radio-0 object");
    let config1 = configs.get("radio-1").expect("Missing radio-1 object");

    [load_radio(config0), load_radio(config1)]
}

/// Send a packet from one radio to the other
fn send_receive(tx: &mut Radio, rx: &mut Radio, data: &[u8]) {
    // Start RX
    let ch = 1;
    rx.set_channel(&ch).expect("Error setting channel");
    rx.start_receive().expect("Error starting receive");
    let val = rx.get_state().expect("Failed fetching radio state");
    assert_eq!(State::RxOn, val, "Radio state error (RX_ON)");

    // Start send
    tx.set_channel(&ch).expect("Error setting channel");
    tx.start_transmit(data).expect("Error starting TX");

    // Poll on tx and rx complete
    let mut sent = false;
    let mut received = false;
    let mut buff = [0u8; 1024];
    let mut n = 0;

    for _i in 0..10 {
        // Check TX state
        if !sent
            && tx
                .check_transmit()
                .expect("Failed checking radio tx complete")
        {
            println!("Send complete ({:02x?})", data);
            sent = true;
        }

        // Check RX state
        if !received
            && rx
                .check_receive(false)
                .expect("error polling on radio receive")
        {
            // Fetch received packet
            let (len, info) = rx
                .get_received(&mut buff)
                .expect("Failed fetching received packet");
            n = len;
            received = true;
            println!("Receive complete ({:?} {:02x?})", info, &buff[..n]);

            assert!((-100..0).contains(&info.rssi()), "RSSI out of range");
        }

        if sent && received {
            break;
        }

        thread::sleep(Duration::from_millis(100));
    }

    assert!(sent, "Send not completed");
    assert!(received, "Receive not completed");
    assert_eq!(data, &buff[..n]);
}

/// Both radios respond with the expected part and manufacturer IDs
#[test]
#[ignore]
fn device_info() {
    let _lock = lock_radios();

    for (n, radio) in load_radios().iter_mut().enumerate() {
        let info = radio.info().unwrap();
        println!("radio-{}: {:02x?}", n, info);

        assert_eq!(info.part, device::PART_NUM, "radio-{} part number", n);
        assert_eq!(info.mfr, MANUFACTURER_ID, "radio-{} manufacturer ID", n);
    }
}

/// Registers hold the driver configuration following initialisation
#[test]
#[ignore]
fn initial_config() {
    let _lock = lock_radios();

    for (n, radio) in load_radios().iter_mut().enumerate() {
        assert_eq!(State::Idle, radio.get_state().unwrap(), "radio-{} state", n);
        assert_eq!(
            defaults::CHANNEL,
            radio.get_channel().unwrap(),
            "radio-{} channel",
            n
        );

        let val = radio.reg_read(Register::PHY_CC_CCA).unwrap();
        assert_eq!((val >> 5) & 0x03, 1, "radio-{} CCA mode", n);

        let val = radio.reg_read(Register::CSMA_BE).unwrap();
        assert_eq!(defaults::MINBE, val & 0x0f, "radio-{} MINBE", n);
        assert_eq!(defaults::MAXBE, (val >> 4) & 0x0f, "radio-{} MAXBE", n);

        let val = radio.reg_read(Register::XAH_CTRL_0).unwrap();
        assert_eq!(
            defaults::MAX_CSMA_BACKOFFS,
            (val >> 1) & 0x07,
            "radio-{} CSMA backoffs",
            n
        );

        let val = radio.reg_read(Register::XAH_CTRL_1).unwrap();
        assert_eq!(1, (val >> 1) & 0x01, "radio-{} promiscuous mode", n);

        let val = radio.reg_read(Register::TRX_CTRL_1).unwrap();
        assert_eq!(1, (val >> 5) & 0x01, "radio-{} auto CRC", n);
        assert_eq!(1, (val >> 1) & 0x01, "radio-{} IRQ mask mode", n);
    }
}

/// State commands move the device between operating states
#[test]
#[ignore]
fn state_transitions() {
    let _lock = lock_radios();

    for (n, radio) in load_radios().iter_mut().enumerate() {
        for state in [
            State::PllOn,
            State::RxOn,
            State::PllOn,
            State::Idle,
            State::RxOn,
            State::Idle,
        ] {
            radio.set_state(state).unwrap();
            println!("radio-{}: {:?}", n, radio.get_state().unwrap());

            assert_eq!(radio.get_state().unwrap(), state, "radio-{}", n);
        }
    }
}

/// Radios enter sleep via SLP_TR and wake with their registers accessible
#[test]
#[ignore]
fn sleep_wake() {
    let _lock = lock_radios();

    for (n, radio) in load_radios().iter_mut().enumerate() {
        radio.set_state(State::Sleep).unwrap();
        assert_eq!(State::Sleep, radio.get_state().unwrap(), "radio-{}", n);
        thread::sleep(Duration::from_millis(5));

        // Registers are not accessible while sleeping
        let val = radio.reg_read(Register::PART_NUM).unwrap();
        assert_ne!(device::PART_NUM, val, "radio-{} responding while asleep", n);

        radio.set_state(State::Idle).unwrap();
        assert_eq!(State::Idle, radio.get_state().unwrap(), "radio-{}", n);

        let val = radio.reg_read(Register::PART_NUM).unwrap();
        assert_eq!(device::PART_NUM, val, "radio-{} not responding", n);
    }
}

/// Radios sharing a bus are addressed separately
#[test]
#[ignore]
fn radios_are_independent() {
    let _lock = lock_radios();

    let mut radios = load_radios();

    // Registers are written per radio
    for (n, radio) in radios.iter_mut().enumerate() {
        radio.set_channel(&(2 + n as u8)).unwrap();
    }
    for (n, radio) in radios.iter_mut().enumerate() {
        assert_eq!(radio.get_channel().unwrap(), 2 + n as u8, "radio-{}", n);
    }

    // State changes apply to the addressed radio only
    radios[0].set_state(State::RxOn).unwrap();
    assert_eq!(radios[0].get_state().unwrap(), State::RxOn);
    assert_eq!(radios[1].get_state().unwrap(), State::Idle);

    radios[1].set_state(State::Sleep).unwrap();
    assert_eq!(radios[0].get_state().unwrap(), State::RxOn);
    assert_eq!(radios[1].get_state().unwrap(), State::Sleep);

    for radio in radios.iter_mut() {
        radio.set_state(State::Idle).unwrap();
        assert_eq!(radio.get_state().unwrap(), State::Idle);
    }
}

/// Packets are sent and received in both directions
#[test]
#[ignore]
fn tx_rx() {
    let _lock = lock_radios();

    let [mut radio0, mut radio1] = load_radios();

    println!("Testing send/receive (radio-1 to radio-0)");
    send_receive(&mut radio1, &mut radio0, &[0x11, 0x22, 0x33]);

    println!("Testing send/receive (radio-0 to radio-1)");
    send_receive(&mut radio0, &mut radio1, &[0xaa; 100]);
}
