// SPDX-License-Identifier: GPL-3.0-only
//! USART1 on the RX pad (PB7), one wire for both directions, at 115200 baud. External apps drive
//! it themselves: they get its registers in an MPU region that their memory doesn't use.

use core::ptr::{read_volatile, write_volatile};
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use cortex_m::peripheral::MPU;
use stm32h7::stm32h725::RCC;

/// 1 KiB of registers.
const USART1: u32 = 0x4001_1000;
/// Read and write for apps, no execution, shared device, 1 KiB.
const REGION: u32 = 0x1305_0013;
const GPIOB: u32 = 0x5802_0400;
/// PLL3 runs USART1 at 135 MHz, like under Epsilon, so that apps can use the same dividers.
const BRR: u32 = 135_000_000 / 115_200;

/// Whether the app in front may use the port.
static LENT: AtomicBool = AtomicBool::new(false);
/// The region lent to the port, or 0, and what it held.
static NUMBER: AtomicU32 = AtomicU32::new(0);
static BASE: AtomicU32 = AtomicU32::new(0);
static ATTRIBUTES: AtomicU32 = AtomicU32::new(0);

fn modify(register: u32, mask: u32, value: u32) {
    let register = register as *mut u32;
    unsafe { write_volatile(register, read_volatile(register) & !mask | value) };
}

fn write(offset: u32, value: u32) {
    unsafe { write_volatile((USART1 + offset) as *mut u32, value) };
}

/// Lends the port to the app about to run, or takes it back. Takes effect in `map`.
pub fn lend(external: bool) {
    LENT.store(external, Ordering::Relaxed);
    // A full key scan outlasts the 16-byte receive FIFO.
    n0120_hardware::set_fast_keyboard_scan(external);
}

/// Puts the lent region back as it was, for `memory::map_pages` to set up.
pub fn reclaim() {
    let number = NUMBER.swap(0, Ordering::Relaxed);
    if number == 0 {
        return;
    }
    let mpu = unsafe { &*MPU::PTR };
    unsafe {
        mpu.rnr.write(number);
        mpu.rasr.write(0);
        mpu.rbar.write(BASE.load(Ordering::Relaxed));
        mpu.rasr.write(ATTRIBUTES.load(Ordering::Relaxed));
    }
}

/// Gives the port an app region with all of its pages hidden.
pub fn map() {
    if !LENT.load(Ordering::Relaxed) || crate::exam::active() {
        return;
    }
    let mpu = unsafe { &*MPU::PTR };
    for number in 1..16 {
        unsafe { mpu.rnr.write(number) };
        let attributes = mpu.rasr.read();
        if attributes & 1 != 0 && attributes >> 8 & 0xFF == 0xFF {
            BASE.store(mpu.rbar.read(), Ordering::Relaxed);
            ATTRIBUTES.store(attributes, Ordering::Relaxed);
            NUMBER.store(number, Ordering::Relaxed);
            unsafe {
                mpu.rasr.write(0);
                mpu.rbar.write(USART1);
                mpu.rasr.write(REGION);
            }
            break;
        }
    }
    cortex_m::asm::dsb();
    cortex_m::asm::isb();
}

fn wait(mut done: impl FnMut() -> bool) {
    let _ = (0..100_000).any(|_| done());
}

/// Starts PLL3 from the 4 MHz CSI, which already feeds PLL1, with 135 MHz on its Q output.
fn start_clock(rcc: &stm32h7::stm32h725::rcc::RegisterBlock) {
    rcc.cr().modify(|_, w| w.pll3on().clear_bit());
    wait(|| rcc.cr().read().pll3rdy().bit_is_clear());
    rcc.pllckselr().modify(|_, w| unsafe { w.divm3().bits(2) });
    rcc.pllcfgr().modify(|_, w| unsafe {
        w.pll3fracen()
            .clear_bit()
            .pll3vcosel()
            .wide_vco()
            .pll3rge()
            .bits(1)
            .divp3en()
            .disabled()
            .divq3en()
            .enabled()
            .divr3en()
            .disabled()
    });
    rcc.pll3divr()
        .modify(|_, w| unsafe { w.divn3().bits(135 - 1).divq3().bits(2 - 1) });
    rcc.cr().modify(|_, w| w.pll3on().set_bit());
    wait(|| rcc.cr().read().pll3rdy().bit_is_set());
}

/// Sets the port up, or turns it off in exam mode. Also needed after standby.
pub fn init() {
    cortex_m::interrupt::free(|_| {
        let rcc = unsafe { &*RCC::ptr() };
        rcc.ahb4enr().modify(|_, w| w.gpioben().enabled());
        rcc.apb2enr().modify(|_, w| w.usart1en().enabled());
        let _ = rcc.apb2enr().read().bits();
        write(0x00, 0); // CR1: the rest can only change while the port is disabled.

        // PB6 and PB7 in MODER: analog is 0b11, alternate function 0b10.
        if crate::exam::active() {
            modify(GPIOB, 0xF << 12, 0xF << 12);
            rcc.apb2enr().modify(|_, w| w.usart1en().disabled());
            rcc.cr().modify(|_, w| w.pll3on().clear_bit());
            return;
        }
        start_clock(rcc);
        rcc.d2ccip2r().modify(|_, w| w.usart16910sel().pll3_q());
        modify(GPIOB + 0x04, 0, 1 << 7); // Open-drain.
        modify(GPIOB + 0x08, 0, 0b11 << 14); // High speed.
        modify(GPIOB + 0x0C, 0b11 << 14, 0b01 << 14); // Pull-up.
        modify(GPIOB + 0x20, 0xF << 28, 7 << 28); // AF7.
        modify(GPIOB, 0xF << 12, 0b1011 << 12);

        write(0x04, 1 << 15); // CR2: SWAP, so that PB7 transmits.
        write(0x08, 1 << 3); // CR3: HDSEL, half-duplex.
        write(0x0C, BRR);
        write(0x10, 0); // GTPR: a marker here would tell apps they may also reach RCC and GPIOB.
        write(0x00, 0x2000_000D); // FIFOEN, TE, RE, UE.
    });
}
