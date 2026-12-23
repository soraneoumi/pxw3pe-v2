// SPDX-License-Identifier: GPL-2.0

//! The four tuners as DVB frontends: tuning, signal reports, the satellite frontends' LNB
//! requests (`lnb.rs`), and stream start/stop.

use crate::{
    dvb::{self, Feed, Signal},
    hw::{Board, sleep_ms},
    lnb::Lnb,
    log::{self, Level},
    proto::{
        episodes::{Report, Source},
        i2c,
        isdb::{self, Hw},
        nmi::{self, Nmi},
        tally::{Failures, Reception},
        tc90522::{self, StreamSelect},
        tda2014x::Lna,
        ts::Routing,
    },
    stream::Stream,
};
use core::{
    fmt,
    sync::atomic::{AtomicBool, AtomicU64, Ordering},
};
use kernel::{
    new_mutex,
    prelude::*,
    sync::{Arc, Mutex},
};

/// Chip-level access for the tuning logic. Every operation takes the I2C bus for itself only, so
/// that the sleeps in the tuning sequences do not block the other tuners.
struct BoardHw<'a> {
    board: &'a Board,
}

/// The 8-bit write address of the 7-bit address `addr`.
fn write_addr(addr: u8) -> u8 {
    addr << 1
}

impl Hw for BoardHw<'_> {
    type Error = i2c::Error;

    fn demod_write(&mut self, addr: u8, reg: u8, value: u8) -> Result<(), i2c::Error> {
        self.board.bus().write_reg(write_addr(addr), reg, &[value])
    }

    fn demod_read(&mut self, addr: u8, reg: u8, buf: &mut [u8]) -> Result<(), i2c::Error> {
        self.board.bus().read_reg_rs(write_addr(addr), reg, buf)
    }

    fn gate_write(&mut self, addr: u8, tuner: u8, data: &[u8]) -> Result<(), i2c::Error> {
        self.board.bus().gate_write(write_addr(addr), tuner, data)
    }

    fn gate_read(
        &mut self,
        addr: u8,
        tuner: u8,
        sub: &[u8],
        buf: &mut [u8],
    ) -> Result<(), i2c::Error> {
        self.board
            .bus()
            .gate_read(write_addr(addr), tuner, sub, buf)
    }

    fn sleep_ms(&mut self, ms: u32) {
        sleep_ms(ms);
    }
}

/// Waits up to [`LNA_LOCK_WAIT_MS`] for the satellite core at `addr` to lock and
/// [`LNA_CN_SETTLE_MS`] more for its estimate to settle, then averages [`LNA_CN_SAMPLES`] C/N
/// readings [`LNA_CN_GAP_MS`] apart, in 0.001 dB; `None` without lock. The lock and the C/N are
/// the transponder's, whether or not it carries the TSID that was asked for.
fn cn_after_lock(hw: &mut BoardHw<'_>, addr: u8) -> Result<Option<i32>, isdb::Error<i2c::Error>> {
    let mut waited = 0;
    while isdb::status_s(hw, addr, None)?.fe_status & tc90522::FE_HAS_LOCK == 0 {
        if waited >= LNA_LOCK_WAIT_MS {
            return Ok(None);
        }
        sleep_ms(LNA_LOCK_POLL_MS);
        waited += LNA_LOCK_POLL_MS;
    }
    sleep_ms(LNA_CN_SETTLE_MS);
    let (mut sum, mut n) = (0i64, 0i64);
    for _ in 0..LNA_CN_SAMPLES {
        sleep_ms(LNA_CN_GAP_MS);
        if let Some(cn) = isdb::status_s(hw, addr, None)?.cnr_mdb {
            sum += i64::from(cn);
            n += 1;
        }
    }
    Ok((n > 0).then(|| (sum / n) as i32))
}

/// Finds the demodulator group of the board, and returns its 7-bit base address.
pub(crate) fn probe(board: &Board) -> Result<u8, isdb::ProbeError> {
    isdb::probe(&mut BoardHw { board })
}

fn error_code(e: isdb::Error<i2c::Error>) -> Error {
    match e {
        isdb::Error::Bus(_) | isdb::Error::Calibration => EIO,
        isdb::Error::UnsupportedChip(_) => ENODEV,
        isdb::Error::Frequency => EINVAL,
    }
}

/// Logs that `what` failed on `tuner` with `e`, which the error code returned alone would not
/// tell, and returns that code.
fn failed(tuner: usize, what: fmt::Arguments<'_>, e: isdb::Error<i2c::Error>) -> Error {
    pr_warn!("tuner {}: {} failed: {:?}\n", tuner, what, e);
    error_code(e)
}

/// Why a tuner could not be initialised.
pub(crate) struct InitError {
    /// The tuner (0..=3) whose core or tuner chip failed.
    pub(crate) tuner: usize,
    pub(crate) cause: isdb::Error<i2c::Error>,
}

impl InitError {
    /// The error to return to the kernel.
    pub(crate) fn errno(&self) -> Error {
        error_code(self.cause)
    }
}

/// How long the first lock of a satellite tuner is waited for before an LNA code counts as not
/// locking, in milliseconds; a BS transponder locks within 300 ms of the tune here.
const LNA_LOCK_WAIT_MS: u32 = 600;
const LNA_LOCK_POLL_MS: u32 = 20;
/// Time between lock and the first C/N sample: the demodulator's C/N estimate climbs for about
/// 150 ms after it locks (15.6 to 16.2 dB in that time, and from 7 dB on a re-lock), so earlier
/// samples read low, the code measured after a switch most of all.
const LNA_CN_SETTLE_MS: u32 = 150;
/// C/N samples averaged per LNA code, and their spacing. The estimate updates about every 36 ms, so
/// samples closer than that repeat a value.
const LNA_CN_SAMPLES: u32 = 3;
const LNA_CN_GAP_MS: u32 = 40;
/// How much better, in 0.001 dB, `Lna::Full` has to measure to be chosen over `Lna::Least`: a
/// smaller difference is within the sample spread, and of two codes that measure alike `Least` is
/// the one that does not overload when the input level rises.
const LNA_FULL_MARGIN_MDB: i32 = 300;

/// The satellite tuner behind the other one. Their TDA2014x form a chain: tuner 0 sits at the
/// antenna input, and tuner 1 takes its signal from the loop-through output of tuner 0, behind
/// tuner 0's LNA.
const SAT_DOWNSTREAM: usize = 1;

/// State of the two satellite tuners beyond the bus.
///
/// The chain gives each tuner its own best LNA code: tuner 0 receives the full input level and
/// tuner 1 a lower one, so the code that is best for one can cost the other several dB or its
/// lock. It also makes a switch of the LNA gain reach one way only. Switching tuner 1's leaves
/// tuner 0 untouched. Switching tuner 0's takes tuner 1's carrier away for up to 160 ms and
/// changes the level tuner 1 receives. So tuner 1 compares the two codes at every tune, and
/// tuner 0 only while the frontend of tuner 1 is closed; with it open, a tune of tuner 0 leaves the
/// LNA code as its chip holds it, which is the choice of its last comparison (the chip keeps the
/// code through sleep), and nothing is switched under the running stream.
struct SatState {
    /// Which satellite frontends are open (`Tuner::init` until `Tuner::sleep`).
    open: [bool; 2],
    /// The stream each satellite tuner was last tuned to. A TSID limits the lock the status reports
    /// to transponders that carry it (`isdb::status_s`); a position becomes the TSID found there
    /// at the first status read with lock (`Core::status`).
    stream: [StreamSelect; 2],
    /// Per satellite tuner: a status read since the last tune found the TSID missing from the
    /// transponder, which is logged once per tune.
    tsid_missing_logged: [bool; 2],
}

/// What a tune leaves behind for the stream: how long the demodulator must have reported lock
/// before its packets are delivered (`Tuner::read_signal`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Tuned {
    pub(crate) settle_us: u64,
}

/// How long after the first lock report the packets are still dropped. The demodulator loses single
/// packets while it finishes acquiring, for up to 0.6 s after a terrestrial tune, and for about a
/// second after a change of the satellite LNA gain; the status poll that sees the lock runs every
/// 200 ms.
const LOCK_SETTLE_US: u64 = 500_000;
const LOCK_SETTLE_AFTER_GAIN_SWITCH_US: u64 = 1_000_000;

/// Per-card state shared by the tuners.
///
/// Lock order: a core's mutex, or the LNB mutex (`lnb::Lnb`), and then the I2C bus; never two core
/// mutexes, and never a core mutex inside the LNB mutex or the other way round.
#[pin_data]
pub(crate) struct Core {
    board: Arc<Board>,
    stream: Arc<Stream>,
    routing: Routing,
    /// The mutex of a demodulator core serialises everything done to the core and the tuner
    /// behind it. The satellite cores share one, with the state of their chain of TDA2014x; each
    /// terrestrial core owns the state of its NMI120, which exists once `init_chips` has run.
    #[pin]
    sat: Mutex<SatState>,
    #[pin]
    ter0: Mutex<Option<Nmi>>,
    #[pin]
    ter1: Mutex<Option<Nmi>>,
    /// The supply the satellite frontends request.
    lnb: Arc<Lnb>,
}

impl Core {
    /// Creates the shared state; the card must already be powered.
    pub(crate) fn new(
        board: Arc<Board>,
        stream: Arc<Stream>,
        routing: Routing,
        lnb: Arc<Lnb>,
    ) -> Result<Arc<Self>> {
        Arc::pin_init(
            pin_init!(Core {
                board,
                stream,
                routing,
                sat <- new_mutex!(SatState {
                    open: [false; 2],
                    stream: [StreamSelect::Any; 2],
                    tsid_missing_logged: [false; 2],
                }),
                ter0 <- new_mutex!(None),
                ter1 <- new_mutex!(None),
                lnb,
            }),
            GFP_KERNEL,
        )
    }

    fn hw(&self) -> BoardHw<'_> {
        BoardHw { board: &self.board }
    }

    /// The mutex of terrestrial tuner `tuner` (2 or 3).
    fn terrestrial(&self, tuner: usize) -> &Mutex<Option<Nmi>> {
        if tuner == 2 { &self.ter0 } else { &self.ter1 }
    }

    /// Initialises the demodulator cores and tuners of the whole card, each core followed by its
    /// tuner and every step checked. Each core and its tuner are then stopped until the frontend is
    /// opened.
    pub(crate) fn init_chips(&self) -> Result<(), InitError> {
        // In the order of the cores.
        for tuner in [2, 0, 3, 1] {
            let addr = self.routing.demod_addr(tuner);
            let mut hw = self.hw();
            let result = if tuner < 2 {
                let _core = self.sat.lock();
                isdb::init_s(&mut hw, addr).and_then(|()| isdb::sleep_s(&mut hw, addr))
            } else {
                let mut state = self.terrestrial(tuner).lock();
                isdb::init_t(&mut hw, addr)
                    .and_then(|nmi| isdb::sleep_t(&mut hw, state.insert(nmi), addr))
            };
            result.map_err(|cause| InitError { tuner, cause })?;
        }
        Ok(())
    }

    /// Stops (`asleep`) or restarts the demodulator core of `tuner` and the tuner behind it. A
    /// stopped core sends no TS, so a closed frontend takes nothing from the port's rate and
    /// slack, and the chips of a closed frontend do not run.
    fn set_asleep(&self, tuner: usize, asleep: bool) -> Result {
        let addr = self.routing.demod_addr(tuner);
        let mut hw = self.hw();
        let result = if tuner < 2 {
            let _core = self.sat.lock();
            if asleep {
                isdb::sleep_s(&mut hw, addr)
            } else {
                isdb::wake_s(&mut hw, addr)
            }
        } else {
            let mut state = self.terrestrial(tuner).lock();
            let nmi = state.as_mut().ok_or(ENODEV)?;
            if asleep {
                isdb::sleep_t(&mut hw, nmi, addr)
            } else {
                isdb::wake_t(&mut hw, nmi, addr)
            }
        };
        let what = if asleep { "stopping" } else { "waking" };
        result.map_err(|e| failed(tuner, format_args!("{}", what), e))
    }

    /// Tunes `tuner`; `frequency` and `stream_id` are those of the DVB property cache.
    fn tune(&self, tuner: usize, frequency: u32, stream_id: u32) -> Result<Tuned> {
        let addr = self.routing.demod_addr(tuner);
        let mut settle_us = LOCK_SETTLE_US;
        if tuner < 2 {
            let stream = StreamSelect::from_stream_id(stream_id);
            let mut state = self.sat.lock();
            state.stream[tuner] = stream;
            state.tsid_missing_logged[tuner] = false;
            // The comparison starts from `Least` and switches the gain up to twice; tuner 0's
            // gain is not switched while tuner 1 could be receiving through it.
            let compare = tuner == SAT_DOWNSTREAM || !state.open[SAT_DOWNSTREAM];
            let lna = compare.then_some(Lna::Least);
            isdb::tune_s(
                &mut self.hw(),
                addr,
                frequency,
                stream.tsid().unwrap_or(tc90522::ANY_TS),
                lna,
            )
            .map_err(|e| failed(tuner, format_args!("tuning to {} kHz", frequency), e))?;
            if compare {
                let switched = self.choose_lna(tuner, addr).map_err(|e| {
                    failed(
                        tuner,
                        format_args!("comparing the LNA settings at {} kHz", frequency),
                        e,
                    )
                })?;
                if switched {
                    settle_us = LOCK_SETTLE_AFTER_GAIN_SWITCH_US;
                }
            } else if log::enabled(Level::Info) {
                pr_info!(
                    "satellite tuner {}: LNA setting kept while tuner {} is open\n",
                    tuner,
                    SAT_DOWNSTREAM
                );
            }
        } else {
            let mut state = self.terrestrial(tuner).lock();
            let nmi = state.as_mut().ok_or(ENODEV)?;
            isdb::tune_t(&mut self.hw(), nmi, addr, frequency)
                .map_err(|e| failed(tuner, format_args!("tuning to {} Hz", frequency), e))?;
        }
        Ok(Tuned { settle_us })
    }

    /// Compares the two LNA codes on the signal just tuned with `Lna::Least` and leaves the one
    /// with the better C/N in the chip: `Full` if it locks where `Least` does not or measures
    /// better by [`LNA_FULL_MARGIN_MDB`], `Least` otherwise. `Least` is measured first, right after
    /// the tune's own lock, then `Full` after a switch; each gets the lock wait and the C/N samples
    /// of the `LNA_*` constants; if neither code locks, `Least` stays. Returns whether the chip's
    /// gain was switched after the last measurement, which costs the demodulator about a second of
    /// sporadic packet loss.
    /// Switching down to `Least` is the slower direction: the demodulator takes more than the lock
    /// wait to lock again, and its first readings after that are far too low, which is why `Least`
    /// is never measured after a switch. Runs in the DVB frontend thread with the core's mutex
    /// held, like a tune.
    fn choose_lna(&self, tuner: usize, addr: u8) -> Result<bool, isdb::Error<i2c::Error>> {
        let mut hw = self.hw();
        let least = cn_after_lock(&mut hw, addr)?;
        isdb::set_lna_s(&mut hw, addr, Lna::Full)?;
        let full = cn_after_lock(&mut hw, addr)?;
        let chosen = match (least, full) {
            (None, None) => {
                isdb::set_lna_s(&mut hw, addr, Lna::Least)?;
                if log::enabled(Level::Notice) {
                    pr_notice!(
                        "satellite tuner {}: no lock with either LNA setting\n",
                        tuner
                    );
                }
                return Ok(true);
            }
            (None, Some(_)) => Lna::Full,
            (Some(_), None) => Lna::Least,
            (Some(l), Some(f)) if f >= l.saturating_add(LNA_FULL_MARGIN_MDB) => Lna::Full,
            _ => Lna::Least,
        };
        // The chip holds `Full` at this point.
        let switched = chosen != Lna::Full;
        if switched {
            isdb::set_lna_s(&mut hw, addr, Lna::Least)?;
        }
        if log::enabled(Level::Info) {
            pr_info!(
                "satellite tuner {}: C/N with LNA Least {:?} mdB, with Full {:?} mdB; using {:?}\n",
                tuner,
                least,
                full,
                chosen
            );
        }
        Ok(switched)
    }

    /// Records that the frontend of satellite tuner `tuner` is open.
    fn open_satellite(&self, tuner: usize) {
        self.sat.lock().open[tuner] = true;
    }

    /// Records that the frontend of satellite tuner `tuner` is closed.
    fn close_satellite(&self, tuner: usize) {
        self.sat.lock().open[tuner] = false;
    }

    fn status(&self, tuner: usize) -> Result<isdb::Status, isdb::Error<i2c::Error>> {
        let addr = self.routing.demod_addr(tuner);
        if tuner < 2 {
            let mut state = self.sat.lock();
            let tsid = state.stream[tuner].tsid();
            let mut status = isdb::status_s(&mut self.hw(), addr, tsid)?;
            if let StreamSelect::Slot(slot) = state.stream[tuner] {
                if status.fe_status & tc90522::FE_HAS_LOCK != 0 {
                    // The stream is still muted: this is the first lock since the tune, and the
                    // settle time that starts with it is longer than the change of stream.
                    match isdb::select_slot_s(&mut self.hw(), addr, slot)? {
                        Some(tsid) => state.stream[tuner] = StreamSelect::Tsid(tsid),
                        None => status.fe_status &= !tc90522::FE_HAS_LOCK,
                    }
                }
            }
            if let Some(tsid) = tsid.filter(|_| status.tsid_missing) {
                if !state.tsid_missing_logged[tuner] {
                    state.tsid_missing_logged[tuner] = true;
                    if log::enabled(Level::Notice) {
                        pr_notice!(
                            "satellite tuner {}: the transponder does not carry TSID {:#06x}, \
                             reporting no lock\n",
                            tuner,
                            tsid
                        );
                    }
                }
            }
            Ok(status)
        } else {
            let _core = self.terrestrial(tuner).lock();
            isdb::status_t(&mut self.hw(), addr)
        }
    }
}

/// How long after delivery of a tuner's packets began the demodulator's error statistics are
/// logged, in microseconds. A measurement that began before the demodulator settled still holds
/// the errors of the acquisition, and the longest measurement takes about 2 s (`tc90522::errors_t`,
/// `tc90522::errors_s`).
const STATS_SETTLE_US: u64 = 5_000_000;

/// What the status polls of a tuner log, guarded by `Tuner::log`. The frontend thread and user
/// space read the signal concurrently. Nothing else is locked, and the bus is not used, under that
/// mutex.
struct SignalLog {
    /// What the polls found wrong with the reception while the tuner's packets were delivered.
    reception: Source<Reception>,
    /// Status reads that failed.
    status_failures: Source<Failures<isdb::Error<i2c::Error>>>,
    /// `Board::now_us` of when the stream of the tuner was last unmuted, 0 while it is muted.
    delivering_since_us: u64,
    /// The frequency of the last tune, for the log, in the unit of the DVB property cache.
    frequency: u32,
}

/// One tuner (0, 1: ISDB-S; 2, 3: ISDB-T) as a DVB frontend.
#[pin_data]
pub(crate) struct Tuner {
    index: usize,
    core: Arc<Core>,
    /// The last tune succeeded. The DVB core neither retries a failed tune nor remembers that it
    /// failed, so without this the next status polls would report the lock of whatever the
    /// hardware still receives, which is not what user space asked for.
    tuned: AtomicBool,
    /// `Board::now_us` of the first status poll since the last tune that saw the demodulator
    /// locked, 0 while it has not been; the stream stays muted until `settle_us` after it.
    locked_since_us: AtomicU64,
    /// Settle time the last tune asked for (`Tuned::settle_us`).
    settle_us: AtomicU64,
    #[pin]
    log: Mutex<SignalLog>,
}

impl Tuner {
    /// Creates tuner `index` (0..=3).
    pub(crate) fn new(index: usize, core: Arc<Core>) -> Result<Arc<Self>> {
        Arc::pin_init(
            pin_init!(Tuner {
                index,
                core,
                tuned: AtomicBool::new(false),
                locked_since_us: AtomicU64::new(0),
                settle_us: AtomicU64::new(LOCK_SETTLE_US),
                log <- new_mutex!(SignalLog {
                    reception: Source::new(),
                    status_failures: Source::new(),
                    delivering_since_us: 0,
                    frequency: 0,
                }),
            }),
            GFP_KERNEL,
        )
    }

    fn satellite(&self) -> bool {
        self.index < 2
    }

    /// Mutes the stream of the tuner; `log` is the locked log state.
    fn mute(&self, log: &mut SignalLog) {
        self.core.stream.set_muted(self.index, true);
        log.delivering_since_us = 0;
    }

    /// Ends the episodes of the tuner's log, for a retune or a close, and logs what they report.
    fn close_log(&self) {
        // The time is read under the mutex: the episodes take times that never go back, whatever
        // the order in which callers arrive.
        let (now, frequency, reception, failures) = {
            let mut log = self.log.lock();
            let now = self.core.board.now_us();
            (
                now,
                log.frequency,
                log.reception.close(now),
                log.status_failures.close(now),
            )
        };
        self.log_reports(frequency, reception.as_ref(), failures.as_ref(), now);
    }

    /// Logs the reports of the tuner's log sources at `now`; `frequency` is the tuned one. A
    /// reception report in which nothing was lost (`Reception::lost`) is a notice.
    fn log_reports(
        &self,
        frequency: u32,
        reception: Option<&Report<Reception>>,
        failures: Option<&Report<Failures<isdb::Error<i2c::Error>>>>,
        now: u64,
    ) {
        if let Some(r) = reception {
            let unit = if self.satellite() { "kHz" } else { "Hz" };
            if r.any(Reception::lost) {
                pr_warn!(
                    "tuner {} ({} {}): demodulator: {}\n",
                    self.index,
                    frequency,
                    unit,
                    r.line(now)
                );
            } else if log::enabled(Level::Notice) {
                pr_notice!(
                    "tuner {} ({} {}): demodulator: {}\n",
                    self.index,
                    frequency,
                    unit,
                    r.line(now)
                );
            }
        }
        if let Some(r) = failures {
            pr_warn!("tuner {}: status read {}\n", self.index, r.line(now));
        }
    }

    /// What one status poll of a delivering tuner found wrong at `now`, if anything.
    /// `delivering_since_us` is when delivery began.
    fn finding(
        &self,
        status: &isdb::Status,
        delivering_since_us: u64,
        now: u64,
    ) -> Option<Reception> {
        let unlocked = u32::from(status.fe_status & tc90522::FE_HAS_LOCK == 0);
        let mut layers = [tc90522::LayerErrors::default(); 3];
        if now >= delivering_since_us + STATS_SETTLE_US {
            if let Some(errors) = status.errors {
                for (layer, e) in layers.iter_mut().zip(errors) {
                    if e.errors > 0 {
                        *layer = e;
                    }
                }
            }
        }
        (unlocked > 0 || layers.iter().any(|l| l.errors > 0)).then_some(Reception {
            satellite: self.satellite(),
            unlocked,
            layers,
            cnr_min_mdb: status.cnr_mdb,
        })
    }

    /// Adapter description; the frequency limits are those of the channel tables.
    pub(crate) fn info(index: usize) -> dvb::Info {
        const NAMES: [&kernel::str::CStr; 4] = [
            kernel::c_str!("PX-W3PE V2 ISDB-S 0"),
            kernel::c_str!("PX-W3PE V2 ISDB-S 1"),
            kernel::c_str!("PX-W3PE V2 ISDB-T 0"),
            kernel::c_str!("PX-W3PE V2 ISDB-T 1"),
        ];
        if index < 2 {
            dvb::Info {
                name: NAMES[index],
                satellite: true,
                frequency_min_hz: isdb::S_IF_MIN_KHZ * 1000,
                frequency_max_hz: isdb::S_IF_MAX_KHZ * 1000,
                frequency_stepsize_hz: 1_000,
            }
        } else {
            dvb::Info {
                name: NAMES[index],
                satellite: false,
                frequency_min_hz: nmi::RF_MIN_HZ,
                frequency_max_hz: nmi::RF_MAX_HZ,
                frequency_stepsize_hz: 142_857,
            }
        }
    }
}

impl dvb::Frontend for Tuner {
    fn init(&self) -> Result {
        self.core.stream.begin_core_change(self.index);
        let woken = self.core.set_asleep(self.index, false);
        self.core.stream.end_core_change(self.index);
        woken?;
        // A restarted core reacquires the channel it was tuned to, and what it sends meanwhile
        // has packets missing: it is not delivered before the demodulator has settled, as after
        // a tune. Without a tune since the load nothing is delivered before the first one.
        self.mute(&mut self.log.lock());
        self.locked_since_us.store(0, Ordering::Relaxed);
        if self.satellite() {
            self.core.open_satellite(self.index);
        }
        Ok(())
    }

    // Closing stops the core and ends the LNB request. The request is withdrawn even if stopping
    // the core failed.
    fn sleep(&self) -> Result {
        self.close_log();
        self.core.stream.begin_core_change(self.index);
        let stopped = self.core.set_asleep(self.index, true);
        self.core.stream.end_core_change(self.index);
        if self.satellite() {
            self.core.close_satellite(self.index);
            stopped.and(self.core.lnb.request(self.index, false))
        } else {
            stopped
        }
    }

    fn tune(&self, frequency: u32, stream_id: u32) -> Result {
        // What the polls found on the old channel is logged with its frequency.
        self.close_log();
        self.tuned.store(false, Ordering::Relaxed);
        // Nothing the demodulator emits before it has settled on the new signal is delivered;
        // `read_signal` lifts this. A tune that fails leaves the stream muted: there is no
        // signal to deliver.
        {
            let mut log = self.log.lock();
            self.mute(&mut log);
            log.frequency = frequency;
        }
        self.locked_since_us.store(0, Ordering::Relaxed);
        self.core.stream.begin_core_change(self.index);
        let result = self.core.tune(self.index, frequency, stream_id);
        self.core.stream.end_core_change(self.index);
        self.tuned.store(result.is_ok(), Ordering::Relaxed);
        let tuned = result?;
        self.settle_us.store(tuned.settle_us, Ordering::Relaxed);
        Ok(())
    }

    fn read_signal(&self) -> Result<Signal> {
        self.core.stream.recover(self.index);
        if !self.tuned.load(Ordering::Relaxed) {
            return Ok(Signal::default());
        }
        // The bus is not held under the log's mutex.
        let result = self.core.status(self.index);
        let (now, frequency, reception, failures) = {
            let mut log = self.log.lock();
            // Under the mutex, as in `close_log`.
            let now = self.core.board.now_us();
            match &result {
                Err(e) => log.status_failures.note(Failures::one(*e)),
                Ok(status) => {
                    if status.fe_status & tc90522::FE_HAS_LOCK == 0 {
                        // The settle time runs from the start of an unbroken lock.
                        self.locked_since_us.store(0, Ordering::Relaxed);
                    } else {
                        match self.locked_since_us.load(Ordering::Relaxed) {
                            0 => self.locked_since_us.store(now, Ordering::Relaxed),
                            since if now >= since + self.settle_us.load(Ordering::Relaxed) => {
                                self.core.stream.set_muted(self.index, false);
                                if log.delivering_since_us == 0 {
                                    log.delivering_since_us = now;
                                }
                            }
                            _ => {}
                        }
                    }
                    if log.delivering_since_us != 0 {
                        if let Some(found) = self.finding(status, log.delivering_since_us, now) {
                            log.reception.note(found);
                        }
                    }
                }
            }
            (
                now,
                log.frequency,
                log.reception.look(now),
                log.status_failures.look(now),
            )
        };
        self.log_reports(frequency, reception.as_ref(), failures.as_ref(), now);
        let status = result.map_err(error_code)?;
        let mut signal = Signal {
            status: status.fe_status,
            ..Signal::default()
        };
        if let Some(cnr) = status.cnr_mdb {
            signal.cnr_mdb = cnr;
            signal.cnr_valid = 1;
        }
        Ok(signal)
    }

    fn set_lnb(&self, on: bool) -> Result {
        if !self.satellite() {
            return Err(EINVAL);
        }
        self.core.lnb.request(self.index, on)
    }

    fn start_streaming(&self, feed: Feed) -> Result {
        self.core.stream.start(self.index, feed)
    }

    fn stop_streaming(&self) {
        self.core.stream.stop(self.index);
    }
}
