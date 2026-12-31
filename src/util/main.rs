//! AT86RF212 Radio Driver
//! Command line utility
//
// Copyright 2018-2026 Ryan Kurte

extern crate std;

use clap::Parser;
use tracing::{debug, error, info};

use tracing_subscriber::FmtSubscriber;
use tracing_subscriber::filter::{EnvFilter, LevelFilter};

use driver_pal::hal::{
    DeviceConfig, HalDelay, HalError, HalInputPin, HalInst, HalOutputPin, HalSpi,
};

use radio::*;
use radio_at86rf212::prelude::*;

type Radio = At86Rf212<Io<HalSpi, HalOutputPin, HalOutputPin, HalInputPin, HalDelay>>;

#[derive(Debug, PartialEq, Clone, Parser)]
pub enum Command {
    /// Read device information
    Info,

    #[clap(flatten)]
    Other(helpers::Operation),
}

/// Command line utility for AT86RF212 radio devices
#[derive(Debug, Parser)]
#[clap(name = "at86rf212-util")]
pub struct Options {
    #[clap(subcommand)]
    pub command: Command,

    #[clap(flatten)]
    pub spi_config: DeviceConfig,

    #[clap(long, default_value = "1", env = "RADIO_CHANNEL")]
    /// Radio channel
    pub channel: u8,

    #[clap(long, default_value = "info")]
    /// Configure radio log level
    pub log_level: LevelFilter,
}

/// Build the log filter: `--log-level` sets the default level and `driver_pal` is silenced,
/// then any `RUST_LOG` directives are applied on top so they take precedence
fn log_filter(level: LevelFilter) -> EnvFilter {
    let mut filter = EnvFilter::default()
        .add_directive(level.into())
        .add_directive("driver_pal=off".parse().unwrap());

    if let Ok(env) = std::env::var(EnvFilter::DEFAULT_ENV) {
        for directive in env.split(',').filter_map(|d| d.trim().parse().ok()) {
            filter = filter.add_directive(directive);
        }
    }

    filter
}

fn main() -> Result<(), anyhow::Error> {
    // Load options
    let opts = Options::parse();

    // Initialise logging
    let _ = FmtSubscriber::builder()
        .with_env_filter(log_filter(opts.log_level))
        .without_time()
        .try_init();

    debug!("Connecting to platform SPI");

    let HalInst { base: _, spi, pins } = match HalInst::load(&opts.spi_config) {
        Ok(v) => v,
        Err(e) => {
            return Err(anyhow::anyhow!("Error connecting to platform HAL: {:?}", e));
        }
    };

    debug!("Setting up radio device");

    // Build IO object
    let io = Io {
        spi,
        rst: pins.reset,
        // TODO: add appropriate pins to driver-pal or work out
        // how to better genericise / instantiate this
        slp_tr: pins.led0,
        irq: pins.ready,
        delay: HalDelay {},
    };

    // Build configuration
    let config = Config {
        channel: opts.channel,
        ..Default::default()
    };

    // Instantiate radio
    let mut radio = match At86Rf212::new(io, config) {
        Ok(r) => r,
        Err(e) => {
            return Err(anyhow::anyhow!("Failed to initialise radio: {:?}", e));
        }
    };

    // Execute command
    if let Err(e) = handle_command(&mut radio, &opts.command) {
        return Err(anyhow::anyhow!("Command failed: {:?}", e));
    }

    Ok(())
}

fn handle_command(radio: &mut Radio, cmd: &Command) -> Result<(), Error<HalError, HalError>> {
    match cmd {
        Command::Info => {
            let i = radio.info()?;
            info!("Radio: {:02x?}", i);
        }
        Command::Other(op) => {
            if let Err(e) = helpers::do_operation(radio, op.clone()) {
                error!("Operation error: {:?}", e);
                return Err(Error::Unsupported);
            }
        }
    }

    Ok(())
}
