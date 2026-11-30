// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Signalwerk: OnAir's rust/onair/src/lib.rs with only the crates of the RTL-SDR decoders.

//! The one static library the C++ code links. The member crates' `extern "C"` items are `#[no_mangle]`; the `use` lines link each crate in.
//! Feature `bare` (what CMake builds with) makes the crate `no_std` and installs the panic handler, so the archive carries no Rust `std`.
#![cfg_attr(feature = "bare", no_std)]

pub use onair_adsb as adsb;
pub use onair_ax25 as ax25;
pub use onair_common as common;
pub use onair_net as net;
pub use onair_pager as pager;
pub use onair_proto as proto;

/// Panics must never unwind into C++: abort.
#[cfg(feature = "bare")]
#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    extern "C" {
        fn abort() -> !;
    }
    unsafe { abort() }
}

// The prebuilt `core` still names the unwinding personality routine; with panic=abort nothing ever calls it.
#[cfg(feature = "bare")]
#[no_mangle]
pub extern "C" fn rust_eh_personality() {}
