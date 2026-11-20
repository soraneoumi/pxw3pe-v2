// SPDX-License-Identifier: GPL-2.0

//! The log level: which lines the driver writes to the kernel log.
//!
//! The level belongs to the driver, not to a board: several lines have no board at hand, and one
//! log has one level. It starts at [`Level::Error`] at every module load and is read and set
//! through the LNB node (`uapi/pxw3pe_lnb.h`, `PXW3PE_GET_LOG_LEVEL`, `PXW3PE_SET_LOG_LEVEL`).
//! Only the printing of a line depends on it: the episodes of the repeating faults run the same
//! at every level, and a report whose line is not printed is dropped.

use core::sync::atomic::{AtomicU32, Ordering};
use kernel::prelude::*;

/// What a line is about, in rising order of how routine it is.
///
/// - `Error`: data was lost or an operation failed. Always logged, with `pr_warn!`, `pr_err!` and
///   their `dev_` forms.
/// - `Notice`: something worth knowing happened without loss or failure, or was recovered from.
///   Logged with `pr_notice!` or `dev_notice!`.
/// - `Info`: routine operation. Logged with `pr_info!`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub(crate) enum Level {
    Error = 0,
    Notice = 1,
    Info = 2,
}

/// The level in use; lines of a level above it are not logged.
static LEVEL: AtomicU32 = AtomicU32::new(Level::Error as u32);

/// Whether lines of `level` are logged.
pub(crate) fn enabled(level: Level) -> bool {
    level as u32 <= LEVEL.load(Ordering::Relaxed)
}

/// The level in use, as the ioctl reports it.
pub(crate) fn get() -> u32 {
    LEVEL.load(Ordering::Relaxed)
}

/// Sets the level from the ioctl's value; `EINVAL` for a value that is no level.
pub(crate) fn set(raw: u32) -> Result {
    let level = match raw {
        0 => Level::Error,
        1 => Level::Notice,
        2 => Level::Info,
        _ => return Err(EINVAL),
    };
    LEVEL.store(level as u32, Ordering::Relaxed);
    Ok(())
}
