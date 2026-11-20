// SPDX-License-Identifier: GPL-2.0

//! What the driver logs about each repeating fault, as [`Tally`] values for its episodes
//! ([`super::episodes`]), with their wording.

use super::{episodes::Tally, tc90522::LayerErrors};
use core::fmt;

/// Packets of in-sync transfers whose sync byte carries no tuner's tag, dropped.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Untagged {
    pub(crate) packets: u64,
    /// Leading byte of the first of them.
    pub(crate) byte: u8,
    /// Those of them delivered shortly after a demodulator core of the port had been woken,
    /// tuned or put to sleep: a core that restarts can send an untagged packet.
    pub(crate) after_tune: u64,
}

impl Untagged {
    /// Whether some of the packets came at no core change, so that no restarting core explains
    /// them.
    pub(crate) fn stray(&self) -> bool {
        self.packets > self.after_tune
    }
}

impl Tally for Untagged {
    fn add(&mut self, later: &Self) {
        self.packets += later.packets;
        self.after_tune += later.after_tune;
    }
}

impl fmt::Display for Untagged {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "{} packets without a tuner tag dropped (first byte {:#04x})",
            self.packets, self.byte
        )?;
        if self.after_tune > 0 {
            f.write_str(
                ", some shortly after a core of the port was woken, tuned or put to sleep",
            )?;
        }
        Ok(())
    }
}

/// Most PIDs a [`PidSet`] names.
const PID_SET_LEN: usize = 8;

/// Some of the PIDs a fault was seen on: the first [`PID_SET_LEN`] distinct ones, and whether
/// there were more.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct PidSet {
    pids: [u16; PID_SET_LEN],
    len: u8,
    more: bool,
}

impl PidSet {
    pub(crate) const fn new() -> Self {
        PidSet {
            pids: [0; PID_SET_LEN],
            len: 0,
            more: false,
        }
    }

    fn as_slice(&self) -> &[u16] {
        &self.pids[..usize::from(self.len)]
    }

    pub(crate) fn insert(&mut self, pid: u16) {
        if self.as_slice().contains(&pid) {
            return;
        }
        match self.pids.get_mut(usize::from(self.len)) {
            Some(slot) => {
                *slot = pid;
                self.len += 1;
            }
            None => self.more = true,
        }
    }

    pub(crate) fn merge(&mut self, other: &PidSet) {
        for &pid in other.as_slice() {
            self.insert(pid);
        }
        self.more |= other.more;
    }
}

impl fmt::Display for PidSet {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if self.more {
            write!(f, "more than {} PIDs (", PID_SET_LEN)?;
        } else {
            write!(f, "{} PIDs (", self.len)?;
        }
        for (i, pid) in self.as_slice().iter().enumerate() {
            if i != 0 {
                f.write_str(" ")?;
            }
            write!(f, "{:#06x}", pid)?;
        }
        f.write_str(")")
    }
}

/// Breaks in the packets delivered to a tuner (`ts::check_continuity`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Breaks {
    /// Continuity counter errors, and the PIDs they were on.
    pub(crate) errors: u64,
    /// Packets with the transport error indicator set.
    pub(crate) transport_errors: u64,
    pub(crate) pids: PidSet,
}

impl Breaks {
    /// One continuity error on `pid`.
    pub(crate) fn continuity(pid: u16) -> Self {
        let mut pids = PidSet::new();
        pids.insert(pid);
        Breaks {
            errors: 1,
            transport_errors: 0,
            pids,
        }
    }

    /// One packet flagged with a transport error.
    pub(crate) const fn transport_error() -> Self {
        Breaks {
            errors: 0,
            transport_errors: 1,
            pids: PidSet::new(),
        }
    }
}

impl Tally for Breaks {
    fn add(&mut self, later: &Self) {
        self.errors += later.errors;
        self.transport_errors += later.transport_errors;
        self.pids.merge(&later.pids);
    }
}

impl fmt::Display for Breaks {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if self.errors == 0 {
            return write!(
                f,
                "{} packets flagged with a transport error",
                self.transport_errors
            );
        }
        write!(f, "{} continuity errors on {}", self.errors, self.pids)?;
        if self.transport_errors > 0 {
            write!(
                f,
                ", {} packets flagged with a transport error",
                self.transport_errors
            )?;
        }
        Ok(())
    }
}

/// Input overflows of the bridge: packets arrived that no DMA channel could take.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Overflows {
    pub(crate) count: u64,
}

impl Tally for Overflows {
    fn add(&mut self, later: &Self) {
        self.count += later.count;
    }
}

impl fmt::Display for Overflows {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "TS input overflowed {} times, packets were lost",
            self.count
        )
    }
}

/// DMA transfers that completed with a bad status or length, each of which restarted the port.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct BadTransfers {
    pub(crate) count: u64,
    /// The completion field, the transferred length and the armed length of the first of them.
    pub(crate) code: u8,
    pub(crate) length: u32,
    pub(crate) armed: u32,
}

impl Tally for BadTransfers {
    fn add(&mut self, later: &Self) {
        self.count += later.count;
    }
}

impl fmt::Display for BadTransfers {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "{} DMA transfers failed (first: completion code {}, {} of {} bytes), port restarted",
            self.count, self.code, self.length, self.armed
        )
    }
}

/// Transfers that were not packet aligned, each of which restarted the port.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct LostSync {
    pub(crate) count: u64,
}

impl Tally for LostSync {
    fn add(&mut self, later: &Self) {
        self.count += later.count;
    }
}

impl fmt::Display for LostSync {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "packet sync lost {} times, port restarted", self.count)
    }
}

/// Starts of a port refused because a channel of it was still running.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct BusyStarts {
    pub(crate) count: u64,
}

impl Tally for BusyStarts {
    fn add(&mut self, later: &Self) {
        self.count += later.count;
    }
}

impl fmt::Display for BusyStarts {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "DMA still running at {} starts, port not started",
            self.count
        )
    }
}

/// Reads of a filling transfer's length that the hardware cannot have produced.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct BadFills {
    pub(crate) count: u64,
    /// The length read and the armed length, of the first of them.
    pub(crate) filled: u32,
    pub(crate) armed: u32,
}

impl Tally for BadFills {
    fn add(&mut self, later: &Self) {
        self.count += later.count;
    }
}

impl fmt::Display for BadFills {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "filling transfer read with an impossible length {} times (first: {} of {} bytes)",
            self.count, self.filled, self.armed
        )
    }
}

/// What the status polls of a delivering tuner found wrong with its reception.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Reception {
    /// The tuner is a satellite one, whose layers are named high and low.
    pub(crate) satellite: bool,
    /// Polls that found no lock.
    pub(crate) unlocked: u32,
    /// Per layer, the measurement with the most errors; zero for a layer without.
    pub(crate) layers: [LayerErrors; 3],
    /// The lowest C/N measured, in 0.001 dB.
    pub(crate) cnr_min_mdb: Option<i32>,
}

impl Reception {
    /// Whether packets were lost: a poll found no lock, a terrestrial layer had packets it did
    /// not output, or a satellite layer's count reached its measurement length, when nothing of
    /// the layer got through. Below that a satellite count includes corrected errors
    /// (`tc90522::errors_s`) and proves no loss.
    pub(crate) fn lost(&self) -> bool {
        self.unlocked > 0
            || self.layers.iter().any(|l| {
                if self.satellite {
                    l.packets > 0 && l.errors >= l.packets
                } else {
                    l.errors > 0
                }
            })
    }
}

impl Tally for Reception {
    fn add(&mut self, later: &Self) {
        self.unlocked += later.unlocked;
        for (layer, l) in self.layers.iter_mut().zip(&later.layers) {
            if l.errors > layer.errors {
                *layer = *l;
            }
        }
        self.cnr_min_mdb = match (self.cnr_min_mdb, later.cnr_min_mdb) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (a, b) => a.or(b),
        };
    }
}

impl fmt::Display for Reception {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        // A satellite core has two layers; the third entry stays zero.
        let names: &[&str] = if self.satellite {
            &["high layer", "low layer"]
        } else {
            &["layer A", "layer B", "layer C"]
        };
        let mut first = true;
        let mut part = |f: &mut fmt::Formatter<'_>| {
            let separator = if first { "" } else { "; " };
            first = false;
            f.write_str(separator)
        };
        if self.unlocked > 0 {
            part(f)?;
            write!(f, "no lock in {} status polls", self.unlocked)?;
        }
        for (layer, name) in self.layers.iter().zip(names) {
            if layer.errors > 0 {
                part(f)?;
                // Only a terrestrial core's count is known to be of packets it did not output
                // (`tc90522::errors_t`, `tc90522::errors_s`).
                if self.satellite {
                    write!(
                        f,
                        "{}: up to {} errors per measurement of {} packets",
                        name, layer.errors, layer.packets
                    )?;
                } else {
                    write!(
                        f,
                        "{}: up to {} of {} packets uncorrected per measurement",
                        name, layer.errors, layer.packets
                    )?;
                }
            }
        }
        if let Some(mdb) = self.cnr_min_mdb {
            part(f)?;
            write!(f, "lowest C/N {}.{} dB", mdb / 1000, mdb % 1000 / 100)?;
        }
        Ok(())
    }
}

/// An operation that failed: how often, and the first error.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Failures<E> {
    pub(crate) count: u64,
    pub(crate) first: E,
}

impl<E> Failures<E> {
    /// One failure with `error`.
    pub(crate) const fn one(error: E) -> Self {
        Failures {
            count: 1,
            first: error,
        }
    }
}

impl<E: Copy + fmt::Debug> Tally for Failures<E> {
    fn add(&mut self, later: &Self) {
        self.count += later.count;
    }
}

impl<E: fmt::Debug> fmt::Display for Failures<E> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "failed {} times (first: {:?})", self.count, self.first)
    }
}

/// T=1 exchanges that succeeded after the protocol's error recovery.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct Recoveries {
    pub(crate) edc_errors: u64,
    pub(crate) other_errors: u64,
    pub(crate) retransmissions: u64,
    pub(crate) resynchs: u64,
}

impl Tally for Recoveries {
    fn add(&mut self, later: &Self) {
        self.edc_errors += later.edc_errors;
        self.other_errors += later.other_errors;
        self.retransmissions += later.retransmissions;
        self.resynchs += later.resynchs;
    }
}

impl fmt::Display for Recoveries {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "T=1 exchanges recovered from {} blocks with a wrong checksum and {} late or malformed \
             blocks, with {} retransmissions and {} resynchronisations",
            self.edc_errors, self.other_errors, self.retransmissions, self.resynchs
        )
    }
}

/// Transactions of the I2C engine that found residue of an earlier one and reset the engine.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct BusResets {
    pub(crate) count: u64,
}

impl Tally for BusResets {
    fn add(&mut self, later: &Self) {
        self.count += later.count;
    }
}

impl fmt::Display for BusResets {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "I2C engine found with leftover data and reset {} times",
            self.count
        )
    }
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;
    use std::format;
    use std::string::{String, ToString};

    fn summed<T: Tally>(mut a: T, b: T) -> T {
        a.add(&b);
        a
    }

    fn text(t: impl fmt::Display) -> String {
        t.to_string()
    }

    #[test]
    fn untagged_packets() {
        let a = Untagged {
            packets: 3,
            byte: 0x46,
            after_tune: 0,
        };
        assert_eq!(
            text(a),
            "3 packets without a tuner tag dropped (first byte 0x46)"
        );
        let b = Untagged {
            packets: 2,
            byte: 0x00,
            after_tune: 2,
        };
        let sum = summed(a, b);
        assert_eq!(
            sum,
            Untagged {
                packets: 5,
                byte: 0x46,
                after_tune: 2
            }
        );
        assert_eq!(
            text(sum),
            "5 packets without a tuner tag dropped (first byte 0x46), some shortly after a core \
             of the port was woken, tuned or put to sleep"
        );
        assert_eq!(
            text(Untagged {
                packets: 1,
                byte: 0x07,
                after_tune: 0
            }),
            "1 packets without a tuner tag dropped (first byte 0x07)"
        );
    }

    #[test]
    fn untagged_packets_are_stray_unless_all_came_at_a_core_change() {
        let at_change = Untagged {
            packets: 1,
            byte: 0x00,
            after_tune: 1,
        };
        assert!(!at_change.stray());
        assert!(!summed(at_change, at_change).stray());
        let other = Untagged {
            packets: 1,
            byte: 0x00,
            after_tune: 0,
        };
        assert!(other.stray());
        assert!(summed(at_change, other).stray());
    }

    #[test]
    fn pid_sets_keep_the_first_eight_distinct_pids() {
        let mut s = PidSet::new();
        for pid in [0x0111, 0x0840, 0x0111] {
            s.insert(pid);
        }
        assert_eq!(s.as_slice(), &[0x0111, 0x0840]);
        assert_eq!(text(s), "2 PIDs (0x0111 0x0840)");
        for pid in 0..6 {
            s.insert(pid);
        }
        assert!(!s.more);
        assert_eq!(
            text(s),
            "8 PIDs (0x0111 0x0840 0x0000 0x0001 0x0002 0x0003 0x0004 0x0005)"
        );
        // A known PID does not count as more.
        s.insert(0x0840);
        assert!(!s.more);
        s.insert(0x1FFE);
        assert_eq!(
            text(s),
            "more than 8 PIDs (0x0111 0x0840 0x0000 0x0001 0x0002 0x0003 0x0004 0x0005)"
        );

        let mut a = PidSet::new();
        a.insert(0x0100);
        let mut b = PidSet::new();
        b.insert(0x0100);
        b.insert(0x0200);
        a.merge(&b);
        assert_eq!(a.as_slice(), &[0x0100, 0x0200]);
        assert!(!a.more);
        a.merge(&s);
        assert_eq!(a.len, 8);
        assert!(a.more);
    }

    #[test]
    fn breaks() {
        let one = Breaks::continuity(0x0111);
        assert_eq!(text(one), "1 continuity errors on 1 PIDs (0x0111)");
        let sum = summed(one, Breaks::continuity(0x0840));
        let sum = summed(sum, Breaks::continuity(0x0111));
        assert_eq!(text(sum), "3 continuity errors on 2 PIDs (0x0111 0x0840)");
        let sum = summed(sum, Breaks::transport_error());
        assert_eq!(
            text(sum),
            "3 continuity errors on 2 PIDs (0x0111 0x0840), 1 packets flagged with a transport \
             error"
        );
        let flagged = summed(Breaks::transport_error(), Breaks::transport_error());
        assert_eq!(text(flagged), "2 packets flagged with a transport error");
        let mut many = Breaks::continuity(0);
        for pid in 1..20 {
            many.add(&Breaks::continuity(pid));
        }
        assert_eq!(
            text(many),
            "20 continuity errors on more than 8 PIDs (0x0000 0x0001 0x0002 0x0003 0x0004 0x0005 \
             0x0006 0x0007)"
        );
    }

    #[test]
    fn stream_faults() {
        assert_eq!(
            text(summed(Overflows { count: 1 }, Overflows { count: 2 })),
            "TS input overflowed 3 times, packets were lost"
        );
        let bad = BadTransfers {
            count: 1,
            code: 3,
            length: 12_032,
            armed: 58_656,
        };
        let later = BadTransfers {
            count: 1,
            code: 2,
            length: 0,
            armed: 1,
        };
        assert_eq!(
            text(summed(bad, later)),
            "2 DMA transfers failed (first: completion code 3, 12032 of 58656 bytes), port \
             restarted"
        );
        assert_eq!(
            text(summed(LostSync { count: 1 }, LostSync { count: 1 })),
            "packet sync lost 2 times, port restarted"
        );
        assert_eq!(
            text(BusyStarts { count: 4 }),
            "DMA still running at 4 starts, port not started"
        );
        let fill = BadFills {
            count: 1,
            filled: 100,
            armed: 58_656,
        };
        let later = BadFills {
            count: 2,
            filled: 0,
            armed: 0,
        };
        assert_eq!(
            text(summed(fill, later)),
            "filling transfer read with an impossible length 3 times (first: 100 of 58656 bytes)"
        );
    }

    fn layer(errors: u32, packets: u32) -> LayerErrors {
        LayerErrors { errors, packets }
    }

    #[test]
    fn reception_parts_are_joined() {
        let none = layer(0, 0);
        let t = Reception {
            satellite: false,
            unlocked: 2,
            layers: [layer(5, 512), none, layer(1, 512)],
            cnr_min_mdb: Some(18_456),
        };
        assert_eq!(
            text(t),
            "no lock in 2 status polls; layer A: up to 5 of 512 packets uncorrected per \
             measurement; layer C: up to 1 of 512 packets uncorrected per measurement; lowest C/N \
             18.4 dB"
        );
        let s = Reception {
            satellite: true,
            unlocked: 0,
            layers: [none, layer(49_152, 49_152), none],
            cnr_min_mdb: None,
        };
        assert_eq!(
            text(s),
            "low layer: up to 49152 errors per measurement of 49152 packets"
        );
        let unlocked = Reception {
            satellite: true,
            unlocked: 1,
            layers: [none; 3],
            cnr_min_mdb: None,
        };
        assert_eq!(text(unlocked), "no lock in 1 status polls");
        let cnr = Reception {
            satellite: false,
            unlocked: 0,
            layers: [layer(2, 512), none, none],
            cnr_min_mdb: Some(2_000),
        };
        assert_eq!(
            text(cnr),
            "layer A: up to 2 of 512 packets uncorrected per measurement; lowest C/N 2.0 dB"
        );
    }

    #[test]
    fn reception_is_lost_by_no_lock_or_by_packets_not_output() {
        let none = layer(0, 0);
        let reception = |satellite, unlocked, layers| Reception {
            satellite,
            unlocked,
            layers,
            cnr_min_mdb: Some(10_000),
        };
        assert!(reception(false, 1, [none; 3]).lost());
        assert!(reception(true, 1, [none; 3]).lost());
        // A terrestrial count is of packets not output.
        assert!(reception(false, 0, [none, none, layer(1, 512)]).lost());
        assert!(!reception(false, 0, [none; 3]).lost());
        // A satellite count includes corrected errors; only a full one says nothing got through.
        assert!(!reception(true, 0, [layer(1319, 49_152), none, none]).lost());
        assert!(!reception(true, 0, [none, layer(49_151, 49_152), none]).lost());
        assert!(reception(true, 0, [none, layer(49_152, 49_152), none]).lost());
        // A count without a measurement length is no measurement.
        assert!(!reception(true, 0, [layer(5, 0), none, none]).lost());
    }

    #[test]
    fn reception_keeps_the_worst_measurement_and_the_lowest_c_n() {
        let none = layer(0, 0);
        let a = Reception {
            satellite: false,
            unlocked: 1,
            layers: [layer(5, 512), none, none],
            cnr_min_mdb: None,
        };
        let b = Reception {
            satellite: false,
            unlocked: 0,
            layers: [layer(3, 512), layer(7, 512), none],
            cnr_min_mdb: Some(20_000),
        };
        let c = Reception {
            satellite: false,
            unlocked: 2,
            layers: [layer(9, 512), none, none],
            cnr_min_mdb: Some(19_000),
        };
        let d = Reception {
            satellite: false,
            unlocked: 0,
            layers: [none; 3],
            cnr_min_mdb: Some(25_000),
        };
        let sum = summed(summed(summed(a, b), c), d);
        assert_eq!(
            sum,
            Reception {
                satellite: false,
                unlocked: 3,
                layers: [layer(9, 512), layer(7, 512), none],
                cnr_min_mdb: Some(19_000),
            }
        );
    }

    #[test]
    fn failures_keep_the_first_error() {
        #[derive(Clone, Copy, Debug)]
        enum E {
            Nack,
            Timeout,
        }
        let sum = summed(Failures::one(E::Nack), Failures::one(E::Timeout));
        assert_eq!(sum.count, 2);
        assert_eq!(text(sum), "failed 2 times (first: Nack)");
        assert_eq!(
            format!("status read {}", Failures::one(E::Timeout)),
            "status read failed 1 times (first: Timeout)"
        );
    }

    #[test]
    fn card_and_bus_faults() {
        let r = Recoveries {
            edc_errors: 1,
            other_errors: 0,
            retransmissions: 1,
            resynchs: 0,
        };
        let later = Recoveries {
            edc_errors: 0,
            other_errors: 2,
            retransmissions: 2,
            resynchs: 1,
        };
        assert_eq!(
            text(summed(r, later)),
            "T=1 exchanges recovered from 1 blocks with a wrong checksum and 2 late or malformed \
             blocks, with 3 retransmissions and 1 resynchronisations"
        );
        assert_eq!(
            text(summed(BusResets { count: 1 }, BusResets { count: 1 })),
            "I2C engine found with leftover data and reset 2 times"
        );
    }
}
