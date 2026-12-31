//! AT86RF212 Radio Driver
//! Basic HAL functions for communicating with the radio device
//!
//! This provides decoupling between embedded hal traits and the RF device implementation.
// Copyright 2018-2026 Ryan Kurte

use core::fmt::Debug;

use embedded_hal::delay::DelayNs;
use embedded_hal::digital::{InputPin, OutputPin};
use embedded_hal::spi::{self, Operation, SpiDevice};

use crate::Error;
use crate::log::{Hex, trace};

/// IO container object to centralise IO traits and bounds
///
/// Chip select is managed by the [`SpiDevice`] implementation.
pub struct Io<Spi, Rst, SlpTr, Irq, Delay> {
    /// SPI device (MODE 0, see [`crate::MODE`])
    pub spi: Spi,
    /// Reset pin (active low)
    pub rst: Rst,
    /// Sleep / transmit trigger pin (active high)
    pub slp_tr: SlpTr,
    /// Interrupt request pin (active high)
    pub irq: Irq,
    /// Delay provider
    pub delay: Delay,
}

/// Base trait provides methods for underlying device interaction
pub trait Base {
    type SpiErr: Debug;
    type PinErr: Debug;

    /// SPI write command
    fn spi_write(
        &mut self,
        cmd: &[u8],
        data: &[u8],
    ) -> Result<(), Error<Self::SpiErr, Self::PinErr>>;

    /// SPI read command
    fn spi_read(
        &mut self,
        cmd: &[u8],
        data: &mut [u8],
    ) -> Result<(), Error<Self::SpiErr, Self::PinErr>>;

    /// Reset the device
    fn reset(&mut self) -> Result<(), Error<Self::SpiErr, Self::PinErr>>;

    /// Control SLP_TR pin
    fn slp_tr(&mut self, state: bool) -> Result<(), Error<Self::SpiErr, Self::PinErr>>;

    /// Read IRQ pin state
    fn irq(&mut self) -> Result<bool, Error<Self::SpiErr, Self::PinErr>>;

    /// Delay for the specified time
    fn delay_ms(&mut self, ms: u32);

    /// Delay for the specified time
    fn delay_us(&mut self, us: u32);

    /// Delay for the specified time
    fn delay_ns(&mut self, ns: u32);
}

/// Base trait implementation for Io objects
impl<Spi, Rst, SlpTr, Irq, PinErr, Delay> Base for Io<Spi, Rst, SlpTr, Irq, Delay>
where
    Spi: SpiDevice<u8>,
    <Spi as spi::ErrorType>::Error: Debug,
    Delay: DelayNs,
    Rst: OutputPin<Error = PinErr>,
    SlpTr: OutputPin<Error = PinErr>,
    Irq: InputPin<Error = PinErr>,
    PinErr: Debug,
{
    type SpiErr = <Spi as spi::ErrorType>::Error;
    type PinErr = PinErr;

    fn spi_write(
        &mut self,
        cmd: &[u8],
        data: &[u8],
    ) -> Result<(), Error<Self::SpiErr, Self::PinErr>> {
        let mut t = [Operation::Write(cmd), Operation::Write(data)];

        trace!("SPI write: cmd: {:?} data: {:?}", Hex(cmd), Hex(data));

        self.spi.transaction(&mut t).map_err(Error::Spi)
    }

    fn spi_read(
        &mut self,
        cmd: &[u8],
        data: &mut [u8],
    ) -> Result<(), Error<Self::SpiErr, Self::PinErr>> {
        let mut t = [Operation::Write(cmd), Operation::TransferInPlace(data)];

        let r = self.spi.transaction(&mut t).map_err(Error::Spi);

        trace!("SPI read: cmd: {:?} data: {:?}", Hex(cmd), Hex(data));

        r
    }

    fn reset(&mut self) -> Result<(), Error<Self::SpiErr, Self::PinErr>> {
        // Deassert sleep pin (active high)
        self.slp_tr.set_low().map_err(Error::Pin)?;

        // Assert reset pin (active low)
        self.rst.set_low().map_err(Error::Pin)?;

        // Reset pulse (minimum 625ns)
        self.delay.delay_ms(10);

        // Deassert reset (active low)
        self.rst.set_high().map_err(Error::Pin)?;

        // Wait for init
        self.delay.delay_ms(20);

        Ok(())
    }

    fn slp_tr(&mut self, state: bool) -> Result<(), Error<Self::SpiErr, Self::PinErr>> {
        match state {
            true => self.slp_tr.set_high().map_err(Error::Pin),
            false => self.slp_tr.set_low().map_err(Error::Pin),
        }
    }

    fn irq(&mut self) -> Result<bool, Error<Self::SpiErr, Self::PinErr>> {
        self.irq.is_high().map_err(Error::Pin)
    }

    fn delay_ms(&mut self, ms: u32) {
        self.delay.delay_ms(ms)
    }

    fn delay_us(&mut self, us: u32) {
        self.delay.delay_us(us)
    }

    fn delay_ns(&mut self, ns: u32) {
        self.delay.delay_ns(ns)
    }
}
