# rust-radio-at86rf212

A rust driver (and command line utility) for the Atmel / Microchip AT86RF212 Sub 1GHz ISM band radio IC, based on [ryankurte/libat86rf212](https://github.com/ryankurte/libat86rf212).

## Status

WIP. Basic (non-extended mode) transmit and receive working.

[![GitHub tag](https://img.shields.io/github/tag/rust-iot/rust-radio-at86rf212.svg)](https://github.com/rust-iot/rust-radio-at86rf212)
[![Build Status](https://github.com/rust-iot/rust-radio-at86rf212/actions/workflows/ci.yaml/badge.svg)](https://github.com/rust-iot/rust-radio-at86rf212/actions/workflows/ci.yaml)
[![Crates.io](https://img.shields.io/crates/v/radio-at86rf212.svg)](https://crates.io/crates/radio-at86rf212)
[![Docs.rs](https://docs.rs/radio-at86rf212/badge.svg)](https://docs.rs/radio-at86rf212)

[Open Issues](https://github.com/rust-iot/rust-radio-at86rf212/issues)

- [X] Register operations
- [X] Initialisation
- [X] Polling
- [X] Simple Send
- [X] Simple Receive
- [X] Interrupt pin support
- [X] [radio](https://github.com/rust-iot/radio-hal) `State`, `Channel`, `Power`, `Rssi`, `Interrupts` and `Busy` traits
- [X] Unit testing
- [X] Integration Testing
- [ ] Packet building & parsing
- [ ] Auto ACK
- [ ] Auto Retransmit
- [ ] DMA support

## Usage

Add to your project with `cargo add radio-at86rf212`

Install the utility via one of the following methods:

- `cargo install radio-at86rf212` to install from source
- `cargo binstall radio-at86rf212` to install a pre-compiled binary via [cargo-binstall](https://github.com/ryankurte/cargo-binstall)
- Manually fetch the latest [release](https://github.com/rust-iot/rust-radio-at86rf212/releases/)

### As a `no_std` Library

The utility and its dependencies are enabled by default, to use the driver in a `no_std` project add `default-features = false` to your `Cargo.toml`.

The driver is constructed from an `embedded-hal` `SpiDevice` (which manages chip select), reset and SLP_TR output pins, an IRQ input pin, and a delay provider:

```rust,ignore
use radio::{Receive, Transmit};
use radio_at86rf212::prelude::*;

let io = Io { spi, rst, slp_tr, irq, delay };
let mut radio = At86Rf212::new(io, Config::default())?;

radio.start_transmit(&[0x11, 0x22, 0x33])?;
while !radio.check_transmit()? {}
```

Logging is available via the `defmt` or `tracing` features.

## Testing

Unit tests use [dbrgn/embedded-hal-mock](https://github.com/dbrgn/embedded-hal-mock) and are run with `cargo test`.

Integration testing is run using a Raspberry Pi model 3 with an IO shield and a pair of [XPlained PRO Zigbit + ATRF212B-0-U](http://ww1.microchip.com/downloads/en/devicedoc/atmel-42270-wireless-zigbit-atzb-rf-212b-0-u_datasheet.pdf) modules, using `cargo test -- --ignored`.

The RPi requires `dtparam=spi=on` and `dtoverlay=spi0-0cs` in `/boot/firmware/config.txt`, with the radio connections described in [configs/pi-ci-at86rf212.toml](configs/pi-ci-at86rf212.toml) (an alternate configuration can be specified with the `AT86RF212_TEST_CONFIG` environment variable).

![at86rf212-test-setup](https://user-images.githubusercontent.com/860620/50320284-7cb02b00-0530-11e9-811f-2d256d614a57.jpg)

## Useful Resources

- [AT86RF212 Datasheet](https://ww1.microchip.com/downloads/en/DeviceDoc/doc8168.pdf)
- [libat86rf212](https://github.com/ryankurte/libat86rf212) c driver

## Licensing

This project is licensed under the [Mozilla Public License 2.0](LICENSE.txt).
