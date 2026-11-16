// SPDX-License-Identifier: GPL-2.0

//! Transport stream handling between the DMA buffers and the DVB demux: routing the packets of
//! a bridge port to their tuner, and removing the scrambling the ASIE5606 applies to every
//! packet, with the derivation of its mask from the seed the driver programs into the chip.

/// MPEG-TS packet size.
pub(crate) const PACKET: usize = 188;

/// Most packets in one DMA transfer: 100 ms of the port's full rate, all four tuners streaming
/// (`stream::TARGET_US`). The transfer length is 22 bits wide, so the hardware allows much more.
pub(crate) const MAX_PACKETS_PER_TRANSFER: usize = 4992;

/// Bytes of a DMA buffer: the longest transfer.
pub(crate) const TRANSFER: usize = PACKET * MAX_PACKETS_PER_TRANSFER;

/// Number of tuners of the board.
pub(crate) const TUNERS: usize = 4;

/// Bridge TS input port.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Port {
    /// Carries the demodulator group at 7-bit base address 0x14.
    A,
    /// Carries the demodulator group at 7-bit base address 0x10.
    B,
}

/// Position of each tuner's demodulator core within its group of four: ISDB-S 0 and 1 on the odd
/// cores 1 and 3, ISDB-T 0 and 1 on the even cores 0 and 2.
const POSITION: [u8; TUNERS] = [1, 3, 0, 2];

/// Sync byte tag the demodulator puts on the packets of the core at each position. The tag follows
/// the position and no register write sets it, so it is inferred; a wrong table shows as packets of
/// one tuner arriving at another's demux. It cannot come from the bridge: the four cores share one
/// bridge input.
const TAG_AT_POSITION: [u8; 4] = [0xC7, 0x47, 0x07, 0x87];

/// 7-bit base addresses the demodulator group can have. The group at the first address is wired to
/// port B, the one at the second to port A.
pub(crate) const BASES: [u8; 2] = [0x10, 0x14];

/// Where the four tuners of the board are: the demodulator cores' addresses and the one bridge port
/// their streams arrive on, with the tags that tell them apart.
///
/// Tuner 0 and 1 are ISDB-S, 2 and 3 ISDB-T. This is the only place that knows the table.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Routing {
    base: u8,
    port: Port,
}

impl Routing {
    /// Routing of the board whose demodulator group starts at the 7-bit address `base`; `None`
    /// for an address that is no group of the board.
    pub(crate) fn for_base(base: u8) -> Option<Routing> {
        let port = match BASES.iter().position(|&b| b == base)? {
            0 => Port::B,
            _ => Port::A,
        };
        Some(Routing { base, port })
    }

    /// 7-bit I2C address of the demodulator core of `tuner` (0..=3).
    pub(crate) fn demod_addr(&self, tuner: usize) -> u8 {
        self.base + POSITION[tuner]
    }

    /// Port carrying the stream of `tuner`. All tuners share one port; the other port is never
    /// started.
    pub(crate) fn port(&self, _tuner: usize) -> Port {
        self.port
    }

    /// Tuner (0..=3) a packet received on `port` belongs to, from its sync byte, which the
    /// demodulator replaces with a per-core tag; `None` for anything else, which is not a packet
    /// start.
    pub(crate) fn tuner(&self, port: Port, tag: u8) -> Option<usize> {
        if port != self.port {
            return None;
        }
        POSITION
            .iter()
            .position(|&pos| TAG_AT_POSITION[usize::from(pos)] == tag)
    }
}

/// Number of packets of `transfer` that start with a known tag of `port`.
// `as_chunks` needs Rust 1.88, and the kernel supports older compilers.
#[allow(clippy::chunks_exact_to_as_chunks)]
pub(crate) fn tagged_packets(routing: &Routing, port: Port, transfer: &[u8]) -> usize {
    transfer
        .chunks_exact(PACKET)
        .filter(|packet| routing.tuner(port, packet[0]).is_some())
        .count()
}

/// Fewest packets that [`in_sync`] judges.
pub(crate) const SYNC_SAMPLE: usize = 8;

/// Whether `packets` packets of a transfer, `tagged` of which start with a known tag, are packet
/// aligned: at least half of them do, or there are fewer than [`SYNC_SAMPLE`].
///
/// Misaligned data starts a "packet" with a tag byte by chance, about four times in 256 (4.9
/// packets of the shortest transfer), so one or a few tagged packets prove nothing. The opposite
/// rule, any untagged packet means lost sync, is too strict: a demodulator core that restarts can
/// send an untagged packet (measured), the bridge's treatment of other first bytes is only
/// inferred, and an occasional untagged packet must not restart the stream. Half separates the two
/// cases by a wide margin once there are enough packets: eight misaligned ones pass with a chance
/// of about 4e-6, eight aligned ones with one or two untagged among them always do. Fewer cannot be
/// told apart; the stream delivers a transfer's start early in pieces that can be that short, and
/// judges each piece together with the pieces of the same transfer before it, so a whole transfer
/// is always judged.
pub(crate) fn in_sync(tagged: usize, packets: usize) -> bool {
    packets < SYNC_SAMPLE || tagged * 2 >= packets
}

/// Quiet time after which an episode of untagged packets ends, in microseconds. Untagged packets
/// that recur within it belong to the same episode, so a fault that comes and goes is logged as
/// one episode rather than once per gap.
pub(crate) const UNTAGGED_QUIET_US: u64 = 1_000_000;

/// Age of a running episode at its first report, in microseconds; each later report comes at
/// twice the age of the one before.
const UNTAGGED_FIRST_REPORT_US: u64 = 1_000_000;

/// Gap before an episode, after the end of the one before, that makes it isolated, in
/// microseconds; also the shortest time between two lines about episodes that are not. An
/// isolated episode, the kind the log is for, always gets a line of its own. Episodes closer
/// together share lines, and the time between those doubles with each line, so that a fault that
/// keeps recurring just past the quiet time is not logged once per episode.
const UNTAGGED_LINE_INTERVAL_US: u64 = 60_000_000;

/// Longest time between two lines about episodes that are not isolated, in microseconds, so that
/// what a dense run left gathered is logged within an hour, or with the end of an episode that is
/// running then.
const UNTAGGED_MAX_LINE_INTERVAL_US: u64 = 3_600_000_000;

/// Untagged packets of in-sync transfers found since the previous look.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Untagged {
    pub(crate) packets: u32,
    /// Leading byte of the first of them.
    pub(crate) byte: u8,
    /// A demodulator core of the port had been woken, tuned or put to sleep shortly before one of
    /// them was delivered: a core that restarts can send an untagged packet.
    pub(crate) after_tune: bool,
}

/// One episode of untagged packets, as logged.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Episode {
    pub(crate) start_us: u64,
    /// The last look that found untagged packets.
    pub(crate) last_us: u64,
    pub(crate) packets: u64,
    /// Leading byte of the episode's first untagged packet.
    pub(crate) byte: u8,
    /// Some of them came shortly after a core of the port was woken, tuned or put to sleep.
    pub(crate) after_tune: bool,
}

/// Episodes that ended without a line of their own.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct Gathered {
    pub(crate) episodes: u32,
    pub(crate) packets: u64,
    /// Episodes with packets that came shortly after a core change.
    pub(crate) after_tune: u32,
    /// The last look of the first and of the last of them.
    pub(crate) first_us: u64,
    pub(crate) last_us: u64,
}

impl Gathered {
    fn add(&mut self, e: &Episode) {
        if self.episodes == 0 {
            self.first_us = e.last_us;
        }
        self.episodes += 1;
        self.packets += e.packets;
        self.after_tune += u32::from(e.after_tune);
        self.last_us = e.last_us;
    }
}

/// What to log about the untagged packets of a port. `Gathered` values are empty when nothing
/// was gathered.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum UntaggedReport {
    /// An episode is still going on.
    Ongoing(Episode),
    /// An episode ended, with the ones gathered since the previous line.
    Ended(Episode, Gathered),
    /// Episodes gathered since the previous line, logged once their line was due.
    Gathered(Gathered),
}

/// Gathers the untagged packets of a port into episodes for the log: a line when an episode ends,
/// and while it lasts one after 1, 2, 4, ... seconds. Lines about episodes that are not isolated
/// ([`UNTAGGED_LINE_INTERVAL_US`]), whether they end or go on, come no sooner than the line
/// interval allows, with what was gathered meanwhile. A persistent or recurring fault therefore
/// does not flood the log.
///
/// The packets are dropped where they are found, since no tuner can be told from them. If they
/// are a tuner's, its continuity check in user space would see losses with no other trace, unlike
/// a lost sync or an input overflow, so the episodes are logged. Packets of a piece that the poll
/// delivers before its transfer has enough packets to be judged (`in_sync`) are counted too, also
/// if the completed transfer then turns out to be out of sync and restarts the port.
#[derive(Debug, Default)]
pub(crate) struct UntaggedEpisodes {
    current: Option<Episode>,
    /// When `current` is reported next while it lasts.
    next_report_us: u64,
    /// The last look of the episode that ended last.
    last_end_us: Option<u64>,
    /// When the next line about an episode that is not isolated may come, the time between such
    /// lines, and what was gathered since the last line.
    next_line_us: u64,
    line_interval_us: u64,
    gathered: Gathered,
}

impl UntaggedEpisodes {
    pub(crate) const fn new() -> Self {
        UntaggedEpisodes {
            current: None,
            next_report_us: 0,
            last_end_us: None,
            next_line_us: 0,
            line_interval_us: UNTAGGED_LINE_INTERVAL_US,
            gathered: Gathered {
                episodes: 0,
                packets: 0,
                after_tune: 0,
                first_us: 0,
                last_us: 0,
            },
        }
    }

    /// Takes what one look at the port found at `now_us` and returns what to log, if anything.
    /// `now_us` does not go back between calls.
    pub(crate) fn observe(
        &mut self,
        now_us: u64,
        found: Option<Untagged>,
    ) -> Option<UntaggedReport> {
        match (found, &mut self.current) {
            (Some(f), None) => {
                self.current = Some(Episode {
                    start_us: now_us,
                    last_us: now_us,
                    packets: u64::from(f.packets),
                    byte: f.byte,
                    after_tune: f.after_tune,
                });
                self.next_report_us = now_us + UNTAGGED_FIRST_REPORT_US;
                None
            }
            (Some(f), Some(e)) => {
                e.last_us = now_us;
                e.packets += u64::from(f.packets);
                e.after_tune |= f.after_tune;
                if now_us < self.next_report_us {
                    return None;
                }
                // The next report is at the first doubled age past this one, also when a sparse
                // episode was only seen again well after a report was due.
                while self.next_report_us <= now_us {
                    self.next_report_us = e.start_us + 2 * (self.next_report_us - e.start_us);
                }
                let e = *e;
                if !self.isolated(&e) {
                    if now_us < self.next_line_us {
                        return None;
                    }
                    self.widen_lines();
                }
                self.next_line_us = now_us + self.line_interval_us;
                Some(UntaggedReport::Ongoing(e))
            }
            (None, Some(e)) if now_us >= e.last_us + UNTAGGED_QUIET_US => {
                let e = *e;
                self.current = None;
                let isolated = self.isolated(&e);
                self.last_end_us = Some(e.last_us);
                if isolated {
                    self.line_interval_us = UNTAGGED_LINE_INTERVAL_US;
                } else if now_us < self.next_line_us {
                    self.gathered.add(&e);
                    return None;
                } else {
                    self.widen_lines();
                }
                self.next_line_us = now_us + self.line_interval_us;
                Some(UntaggedReport::Ended(
                    e,
                    core::mem::take(&mut self.gathered),
                ))
            }
            (None, None) if self.gathered.episodes != 0 && now_us >= self.next_line_us => {
                self.widen_lines();
                self.next_line_us = now_us + self.line_interval_us;
                Some(UntaggedReport::Gathered(core::mem::take(
                    &mut self.gathered,
                )))
            }
            (None, _) => None,
        }
    }

    /// Doubles the time to the line after the next one, up to [`UNTAGGED_MAX_LINE_INTERVAL_US`].
    fn widen_lines(&mut self) {
        self.line_interval_us = (2 * self.line_interval_us).min(UNTAGGED_MAX_LINE_INTERVAL_US);
    }

    /// Whether `e` began at least the line interval after the previous episode ended.
    fn isolated(&self, e: &Episode) -> bool {
        match self.last_end_us {
            None => true,
            Some(end) => e.start_us >= end + UNTAGGED_LINE_INTERVAL_US,
        }
    }
}

/// Scrambling scheme of the ASIE5606, selected by its version register.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Scheme {
    /// Version 0x11: XOR mask only.
    Xor,
}

impl Scheme {
    /// Scheme for the version read from register 0x09 as `(raw & 0x3E) >> 1`; `None` for every
    /// other version.
    pub(crate) fn for_version(version: u8) -> Option<Scheme> {
        match version {
            0x11 => Some(Scheme::Xor),
            _ => None,
        }
    }
}

/// The seed the driver programs into the scrambler's registers 0x10..0x1F (`bringup::load_seed`)
/// and derives its mask from. The chip derives the mask it applies from whatever seed it is given,
/// so the value is arbitrary; this one is readable in a register dump.
pub(crate) const SEED: [u8; 16] = *b"pxw3pe V2.0 seed";

/// Fixed bytes of the 14-byte mask of KeyTransfer1 (revealed); bytes 4 and 10 are the parity bits
/// of the two seed halves.
const KT1_MASK: [u8; 14] = [
    0x60, 0x57, 0x79, 0x88, 0x00, 0x00, 0x02, 0x6F, 0x67, 0x40, 0x00, 0x00, 0xFA, 0xCD,
];

/// Byte permutation of KeyTransfer2 and the mask constant of its byte 6 (revealed). Its other
/// constant does not enter the XOR seed.
const KT2_PERMUTATION: [u8; 14] = [
    0x0B, 0x02, 0x01, 0x0D, 0x04, 0x07, 0x06, 0x05, 0x00, 0x0A, 0x03, 0x0C, 0x09, 0x08,
];
const KT2_CONSTANT: u8 = 0x02;

/// Bit `i` is bit 0 of `bytes[i]`.
fn parity_bits(bytes: &[u8]) -> u8 {
    bytes
        .iter()
        .enumerate()
        .fold(0, |acc, (i, &b)| acc | (b & 1) << i)
}

const MASK_112: u128 = (1 << 112) - 1;

fn rotate_right_112(x: u128, n: u32) -> u128 {
    (x >> n | x << (112 - n)) & MASK_112
}

fn from_bytes_14(b: &[u8; 14]) -> u128 {
    let mut le = [0u8; 16];
    le[..14].copy_from_slice(b);
    u128::from_le_bytes(le)
}

fn to_bytes_14(x: u128) -> [u8; 14] {
    let le = x.to_le_bytes();
    let mut out = [0u8; 14];
    out.copy_from_slice(&le[..14]);
    out
}

/// KeyTransfer1: the 16-byte seed to the 14-byte intermediate.
fn key_transfer1(seed: &[u8; 16]) -> [u8; 14] {
    // Bits 1..7 of each seed byte, byte 0 first, form a 112-bit string.
    let bits = seed
        .iter()
        .enumerate()
        .fold(0u128, |acc, (k, &b)| acc | u128::from(b >> 1) << (7 * k));
    // The string is packed into bytes starting at bit 56.
    let packed = rotate_right_112(bits, 56);
    let mut mask = KT1_MASK;
    mask[4] = parity_bits(&seed[..8]);
    mask[10] = parity_bits(&seed[8..]);
    // Output byte k is (x[k+7] << 5) | (x[k+6] >> 3), indices mod 14.
    to_bytes_14(rotate_right_112(packed ^ from_bytes_14(&mask), 51))
}

/// KeyTransfer2: the intermediate to the 4-byte XOR seed. It forms 14 bytes, the intermediate
/// permuted and XORed with a mask, and takes the XOR seed from seven of them (0, 1, 3, 6, 8, 9,
/// 12); the other seven do not enter it and are not computed.
fn key_transfer2(seed: &[u8; 16], k1: &[u8; 14]) -> [u8; 4] {
    let lo = parity_bits(&seed[..8]);
    let hi = parity_bits(&seed[8..]);
    let r = |k: usize, mask: u8| k1[usize::from(KT2_PERMUTATION[k])] ^ mask;
    let (r0, r1, r3, r6) = (r(0, hi), r(1, lo), r(3, hi), r(6, KT2_CONSTANT));
    let (r8, r9, r12) = (r(8, hi), r(9, hi), r(12, lo));
    [
        r8 << 4 | r9 >> 4,
        r9 << 4 | r12 >> 4,
        (r1 & 0xF0) | r3 >> 4,
        (r6 & 0xF0) | (r0 & 0x0F),
    ]
}

/// The 4-byte XOR seed the scrambler derives from `seed`.
pub(crate) fn xor_seed(seed: &[u8; 16]) -> [u8; 4] {
    key_transfer2(seed, &key_transfer1(seed))
}

/// Order in which the XOR seed bytes form the 8-byte mask (the revealed order).
const MASK_ORDER: [usize; 8] = [0, 0, 3, 1, 0, 2, 1, 2];

/// Removes the per-packet scrambling. The 4-byte header is never scrambled; the whole 184-byte
/// payload always is, independently of the packet's own scrambling control bits.
pub(crate) struct Descrambler {
    mask: [u8; 8],
}

impl Descrambler {
    /// Builds the descrambler for a chip programmed with `seed`.
    pub(crate) fn new(seed: &[u8; 16]) -> Self {
        let xor = xor_seed(seed);
        Descrambler {
            mask: MASK_ORDER.map(|i| xor[i]),
        }
    }

    /// Descrambles one packet in place.
    // `as_chunks_mut` would avoid the conversion below but needs Rust 1.88, and the kernel
    // supports older compilers.
    #[allow(clippy::chunks_exact_to_as_chunks)]
    pub(crate) fn packet(&self, packet: &mut [u8; PACKET]) {
        for chunk in packet[4..].chunks_exact_mut(8) {
            for (b, m) in chunk.iter_mut().zip(self.mask) {
                *b ^= m;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn routing(base: u8) -> Routing {
        Routing::for_base(base).expect("a base of the board")
    }

    #[test]
    fn routing_table_for_both_bases() {
        // Tuner, demodulator core, tag; the port follows the base.
        let table = [(0, 1, 0x47), (1, 3, 0x87), (2, 0, 0xC7), (3, 2, 0x07)];
        for (base, port) in [(0x10, Port::B), (0x14, Port::A)] {
            let r = routing(base);
            for (tuner, position, tag) in table {
                assert_eq!(r.demod_addr(tuner), base + position, "base {base:#x}");
                assert_eq!(r.port(tuner), port);
                assert_eq!(r.tuner(port, tag), Some(tuner));
            }
        }
    }

    #[test]
    fn only_the_wired_port_and_known_tags_route() {
        let b = routing(0x10);
        assert_eq!(b.tuner(Port::A, 0x47), None);
        let a = routing(0x14);
        assert_eq!(a.tuner(Port::B, 0xC7), None);
        for tag in 0..=0xFF {
            let known = [0x47, 0x87, 0xC7, 0x07].contains(&tag);
            assert_eq!(a.tuner(Port::A, tag).is_some(), known, "tag {tag:#x}");
        }
    }

    #[test]
    fn bases_outside_the_board_have_no_routing() {
        for base in [0x00, 0x0F, 0x11, 0x12, 0x13, 0x15, 0x18, 0xFF] {
            assert_eq!(Routing::for_base(base), None, "base {base:#x}");
        }
    }

    #[test]
    fn aligned_transfer_is_in_sync() {
        let r = routing(0x14);
        let mut transfer = [0u8; TRANSFER];
        for start in (0..TRANSFER).step_by(PACKET) {
            transfer[start] = 0x47;
        }
        assert_eq!(
            tagged_packets(&r, Port::A, &transfer),
            MAX_PACKETS_PER_TRANSFER
        );
        assert!(in_sync(MAX_PACKETS_PER_TRANSFER, MAX_PACKETS_PER_TRANSFER));
        // The tags of all four cores count.
        for (n, tag) in [0x87, 0xC7, 0x07].into_iter().enumerate() {
            transfer[PACKET * (5 + n)] = tag;
        }
        assert_eq!(
            tagged_packets(&r, Port::A, &transfer),
            MAX_PACKETS_PER_TRANSFER
        );
        // The other port is never started, so nothing on it is a packet start.
        assert_eq!(tagged_packets(&r, Port::B, &transfer), 0);
    }

    #[test]
    fn too_few_packets_are_not_judged() {
        for packets in 0..SYNC_SAMPLE {
            assert!(in_sync(0, packets), "{packets} packets");
        }
        assert!(!in_sync(0, SYNC_SAMPLE));
        assert!(!in_sync(SYNC_SAMPLE / 2 - 1, SYNC_SAMPLE));
        assert!(in_sync(SYNC_SAMPLE / 2, SYNC_SAMPLE));
        // A restarted core's untagged packet among the first few of a transfer.
        assert!(in_sync(SYNC_SAMPLE - 1, SYNC_SAMPLE));
    }

    #[test]
    fn sync_check_counts_each_of_the_four_tags() {
        let r = routing(0x10);
        let mut transfer = [0u8; TRANSFER];
        for (n, tag) in [0x47, 0x87, 0xC7, 0x07, 0x47, 0x07].into_iter().enumerate() {
            transfer[PACKET * n] = tag;
        }
        assert_eq!(tagged_packets(&r, Port::B, &transfer), 6);
        // Near misses of a tag do not count.
        transfer[PACKET * 6] = 0x46;
        transfer[PACKET * 7] = 0xC6;
        assert_eq!(tagged_packets(&r, Port::B, &transfer), 6);
    }

    #[test]
    fn misaligned_transfer_is_out_of_sync() {
        let r = routing(0x14);
        let mut stream = [0u8; TRANSFER + 1];
        for start in (1..=TRANSFER).step_by(PACKET) {
            stream[start] = 0x47;
        }
        // Read one byte early, no packet start carries its tag. Real misaligned data hits a tag
        // by chance in a few packets only.
        let transfer = &mut stream[..TRANSFER];
        assert_eq!(tagged_packets(&r, Port::A, transfer), 0);
        for n in [0, 1, 2, 3, 5] {
            transfer[PACKET * n] = 0xC7;
        }
        assert_eq!(tagged_packets(&r, Port::A, transfer), 5);
        assert!(!in_sync(5, 312));
        assert!(!in_sync(0, 312));
    }

    #[test]
    fn sync_needs_half_of_the_packets_tagged() {
        for packets in [312, 1000, MAX_PACKETS_PER_TRANSFER] {
            assert!(in_sync(packets / 2, packets));
            assert!(!in_sync(packets / 2 - 1, packets));
            // A few untagged packets (a core that is not locked, or inferred bridge behaviour)
            // do not restart the stream.
            assert!(in_sync(packets - 10, packets));
        }
    }

    fn found(packets: u32, after_tune: bool) -> Option<Untagged> {
        Some(Untagged {
            packets,
            byte: 0x00,
            after_tune,
        })
    }

    const POLL: u64 = 50_000;

    /// Feeds an episode of `looks` looks with one untagged packet each, starting at `start`, and
    /// then quiet looks until it is logged or gathered; returns the end report and the time.
    fn burst(e: &mut UntaggedEpisodes, start: u64, looks: u64) -> (Option<UntaggedReport>, u64) {
        for n in 0..looks {
            assert_eq!(e.observe(start + n * POLL, found(1, false)), None);
        }
        let end = start + (looks - 1) * POLL + UNTAGGED_QUIET_US;
        assert_eq!(e.observe(end - 1, None), None);
        (e.observe(end, None), end)
    }

    #[test]
    fn a_burst_is_reported_once_after_the_quiet_time() {
        let mut e = UntaggedEpisodes::new();
        // 200 ms of untagged packets, as in a short loss of the signal.
        let (r, end) = burst(&mut e, 10_000_000, 5);
        assert_eq!(
            r,
            Some(UntaggedReport::Ended(
                Episode {
                    start_us: 10_000_000,
                    last_us: 10_000_000 + 4 * POLL,
                    packets: 5,
                    byte: 0x00,
                    after_tune: false,
                },
                Gathered::default()
            ))
        );
        // Over: nothing more until the next one.
        for n in 1..2000 {
            assert_eq!(e.observe(end + n * POLL, None), None);
        }
    }

    #[test]
    fn recurrences_within_the_quiet_time_join_the_episode() {
        let mut e = UntaggedEpisodes::new();
        assert_eq!(e.observe(0, found(1, false)), None);
        assert_eq!(e.observe(UNTAGGED_QUIET_US - 1, found(2, true)), None);
        let Some(UntaggedReport::Ended(ep, _)) = e.observe(2 * UNTAGGED_QUIET_US - 1, None) else {
            panic!("ended");
        };
        assert_eq!(
            (ep.packets, ep.last_us - ep.start_us, ep.after_tune),
            (3, UNTAGGED_QUIET_US - 1, true)
        );
    }

    #[test]
    fn a_persistent_fault_is_reported_at_doubling_ages() {
        let mut e = UntaggedEpisodes::new();
        let mut ages = Durations::default();
        let mut now = 0;
        while now <= 10 * UNTAGGED_FIRST_REPORT_US {
            if let Some(r) = e.observe(now, found(1, false)) {
                let UntaggedReport::Ongoing(ep) = r else {
                    panic!("{r:?}");
                };
                ages.push(ep.last_us - ep.start_us);
            }
            now += POLL;
        }
        assert_eq!(
            ages.as_slice(),
            &[1, 2, 4, 8].map(|n| n * UNTAGGED_FIRST_REPORT_US)
        );
        let Some(UntaggedReport::Ended(ep, _)) = e.observe(now + UNTAGGED_QUIET_US, None) else {
            panic!("ended");
        };
        assert_eq!(ep.packets, 201);
    }

    #[test]
    fn a_sparse_episode_is_reported_at_the_next_doubled_age() {
        let mut e = UntaggedEpisodes::new();
        let s = UNTAGGED_FIRST_REPORT_US;
        assert_eq!(e.observe(0, found(1, false)), None);
        assert_eq!(e.observe(s * 9 / 10, found(1, false)), None);
        // Seen again only at 1.8 s: reported, and the next report is due at 2 s, not at 3.6 s or
        // right away.
        assert!(e.observe(s * 18 / 10, found(1, false)).is_some());
        assert_eq!(e.observe(s * 19 / 10, found(1, false)), None);
        assert!(e.observe(2 * s, found(1, false)).is_some());
        // Seen again at 4.5 s: the 4 s report is due and the next one is at 8 s.
        assert_eq!(e.observe(2 * s + s * 9 / 10, found(1, false)), None);
        assert_eq!(e.observe(3 * s + s * 8 / 10, found(1, false)), None);
        assert!(e.observe(4 * s + s / 2, found(1, false)).is_some());
        assert_eq!(e.observe(5 * s + s / 4, found(1, false)), None);
    }

    /// A few values without an allocator.
    #[derive(Default)]
    struct Durations {
        values: [u64; 8],
        len: usize,
    }

    impl Durations {
        fn push(&mut self, v: u64) {
            self.values[self.len] = v;
            self.len += 1;
        }
        fn as_slice(&self) -> &[u64] {
            &self.values[..self.len]
        }
    }

    #[test]
    fn the_first_packet_byte_is_kept() {
        let mut e = UntaggedEpisodes::new();
        let at = |byte| {
            Some(Untagged {
                packets: 1,
                byte,
                after_tune: false,
            })
        };
        assert_eq!(e.observe(0, at(0x46)), None);
        assert_eq!(e.observe(POLL, at(0xFF)), None);
        let Some(UntaggedReport::Ended(ep, _)) = e.observe(POLL + UNTAGGED_QUIET_US, None) else {
            panic!("ended");
        };
        assert_eq!(ep.byte, 0x46);
    }

    #[test]
    fn isolated_episodes_each_get_a_line() {
        let mut e = UntaggedEpisodes::new();
        let mut start = 0;
        for _ in 0..5 {
            let (r, end) = burst(&mut e, start, 4);
            assert!(
                matches!(r, Some(UntaggedReport::Ended(_, g)) if g == Gathered::default()),
                "{r:?}"
            );
            // A quarter of an hour apart, like the background losses of a channel.
            start = end + 15 * 60_000_000;
        }
    }

    #[test]
    fn recurring_episodes_share_lines_at_doubling_intervals() {
        let mut e = UntaggedEpisodes::new();
        // An episode every 1.5 s for an hour.
        let mut lines = Durations::default();
        let mut start = 0;
        let mut total = 0;
        let mut logged = 0;
        while start < 3_600_000_000 {
            let (r, end) = burst(&mut e, start, 2);
            total += 2;
            match r {
                Some(UntaggedReport::Ended(ep, g)) => {
                    lines.push(end);
                    logged += ep.packets + g.packets;
                }
                None => {}
                Some(r) => panic!("{r:?}"),
            }
            start = end + UNTAGGED_QUIET_US / 2;
        }
        // Each line comes at the first episode end after twice the time between the two before:
        // 1, 2, 4, 8 and 16 minutes (one episode takes 1.55 s).
        let at = lines.as_slice();
        assert_eq!(at.len(), 6, "{at:?}");
        for n in 1..at.len() {
            let interval = (1 << (n - 1)) * UNTAGGED_LINE_INTERVAL_US;
            let gap = at[n] - at[n - 1];
            assert!(
                gap >= interval && gap < interval + 2 * UNTAGGED_QUIET_US,
                "line {n}: {gap}"
            );
        }
        // Once it stops, what is left is logged when its line is due, and nothing is lost.
        let mut now = start;
        let rest = loop {
            now += POLL;
            if let Some(r) = e.observe(now, None) {
                let UntaggedReport::Gathered(g) = r else {
                    panic!("{r:?}");
                };
                break g;
            }
        };
        assert_eq!(logged + rest.packets, total);
        // The interval starts small again after a line with nothing gathered.
        let (r, end) = burst(&mut e, now + 64 * UNTAGGED_LINE_INTERVAL_US, 1);
        assert!(matches!(r, Some(UntaggedReport::Ended(_, g)) if g.episodes == 0));
        let (r, end) = burst(&mut e, end + UNTAGGED_LINE_INTERVAL_US, 1);
        assert!(
            matches!(r, Some(UntaggedReport::Ended(_, g)) if g.episodes == 0),
            "{r:?}"
        );
        let (r, _) = burst(&mut e, end + UNTAGGED_QUIET_US, 1);
        assert_eq!(r, None);
    }

    #[test]
    fn isolated_episodes_after_a_dense_run_get_their_own_lines() {
        let mut e = UntaggedEpisodes::new();
        // An hour of an episode every 1.5 s pushes the line interval up.
        let mut start = 0;
        while start < 3_600_000_000 {
            let (_, end) = burst(&mut e, start, 2);
            start = end + UNTAGGED_QUIET_US / 2;
        }
        // Then one every ten minutes: each is isolated and has a line, the first one with what
        // was still gathered.
        let mut gathered = 0;
        for _ in 0..6 {
            start += 10 * 60_000_000;
            let (r, end) = burst(&mut e, start, 4);
            let Some(UntaggedReport::Ended(ep, g)) = r else {
                panic!("{r:?}");
            };
            assert_eq!(ep.start_us, start);
            gathered += g.episodes;
            start = end;
        }
        assert!(gathered > 0);
    }

    #[test]
    fn long_recurring_episodes_do_not_flood_with_ongoing_lines() {
        let mut e = UntaggedEpisodes::new();
        // Untagged packets for 1.2 s, then 1.5 s of quiet, for an hour.
        let mut lines = 0;
        let mut seen = 0;
        let mut now = 0;
        let mut since = 0;
        while now < 3_600_000_000 {
            let on = now - since < 1_200_000;
            if !on && now - since >= 1_200_000 + UNTAGGED_QUIET_US + 500_000 {
                since = now;
                continue;
            }
            match e.observe(now, if on { found(1, false) } else { None }) {
                Some(UntaggedReport::Ongoing(ep)) => {
                    lines += 1;
                    seen = seen.max(ep.packets);
                }
                Some(UntaggedReport::Ended(..)) | Some(UntaggedReport::Gathered(_)) => lines += 1,
                None => {}
            }
            now += POLL;
        }
        assert!(seen > 0);
        assert!(lines <= 16, "{lines} lines");
    }

    #[test]
    fn gathered_episodes_keep_their_count_times_and_tune_flag() {
        let mut e = UntaggedEpisodes::new();
        let (r, end) = burst(&mut e, 0, 1);
        assert!(matches!(r, Some(UntaggedReport::Ended(..))));
        // Two more within the line interval, one of them after a tune.
        let s1 = end + UNTAGGED_QUIET_US;
        assert_eq!(e.observe(s1, found(3, true)), None);
        assert_eq!(e.observe(s1 + UNTAGGED_QUIET_US, None), None);
        let s2 = s1 + 3 * UNTAGGED_QUIET_US;
        assert_eq!(e.observe(s2, found(4, false)), None);
        assert_eq!(e.observe(s2 + UNTAGGED_QUIET_US, None), None);
        let mut now = s2 + UNTAGGED_QUIET_US;
        let g = loop {
            now += POLL;
            if let Some(r) = e.observe(now, None) {
                let UntaggedReport::Gathered(g) = r else {
                    panic!("{r:?}");
                };
                break g;
            }
        };
        assert_eq!(
            g,
            Gathered {
                episodes: 2,
                packets: 7,
                after_tune: 1,
                first_us: s1,
                last_us: s2,
            }
        );
        assert!(now >= end + UNTAGGED_LINE_INTERVAL_US);
    }

    #[test]
    fn a_day_of_close_episodes_stays_within_a_few_dozen_lines() {
        let mut e = UntaggedEpisodes::new();
        // 100 ms of untagged packets every 50 s, looked at every 50 ms, gaps included.
        let mut lines = 0;
        let mut packets = 0;
        let mut now = 0;
        while now < 24 * 3_600_000_000 {
            let on = now % 50_000_000 < 100_000;
            match e.observe(now, if on { found(1, false) } else { None }) {
                Some(UntaggedReport::Ended(ep, g)) => {
                    lines += 1;
                    packets += ep.packets + g.packets;
                }
                Some(UntaggedReport::Gathered(g)) => {
                    lines += 1;
                    packets += g.packets;
                }
                Some(UntaggedReport::Ongoing(_)) => panic!("100 ms episodes"),
                None => {}
            }
            now += POLL;
        }
        // 1, 2, 4, ... 32 minutes apart, then hourly.
        assert!((24..=32).contains(&lines), "{lines} lines");
        // Nothing is lost but what is still gathered at the end of the day.
        assert!(packets >= 2 * (24 * 3600 / 50 - 72), "{packets} packets");
    }

    /// Values computed with an independent derivation of the chip's key schedule (revealed).
    #[test]
    fn key_transfer_matches_the_verified_derivation() {
        let cases: [([u8; 16], [u8; 14], [u8; 4]); 3] = [
            (
                SEED,
                [
                    0xEC, 0x2A, 0xD7, 0x6D, 0x7E, 0x72, 0x77, 0x33, 0x9F, 0xEB, 0x4F, 0xE3, 0x37,
                    0xD9,
                ],
                [0xC3, 0xFC, 0xFA, 0x73],
            ),
            (
                [0; 16],
                [
                    0xE0, 0xED, 0x0C, 0x08, 0x00, 0x40, 0xBF, 0x19, 0xEC, 0x2A, 0x0F, 0x11, 0x00,
                    0x40,
                ],
                [0x00, 0xF2, 0x04, 0xB1],
            ),
            (
                core::array::from_fn(|i| (i as u8).wrapping_mul(0x9D) ^ 0x5A),
                [
                    0x4D, 0xD8, 0x8A, 0x51, 0x3A, 0x65, 0x82, 0x3B, 0x17, 0xCC, 0xC6, 0x56, 0x44,
                    0x73,
                ],
                [0x76, 0xC6, 0x2D, 0x8C],
            ),
        ];
        for (seed, k1, xor) in cases {
            assert_eq!(key_transfer1(&seed), k1);
            assert_eq!(xor_seed(&seed), xor);
        }
    }

    /// KeyTransfer1 written bit by bit, against the word-wise implementation.
    #[test]
    fn key_transfer1_matches_the_byte_formula() {
        fn reference(seed: &[u8; 16]) -> [u8; 14] {
            let bit = |n: usize| (seed[n / 7] >> (n % 7 + 1)) & 1;
            let pack = |start: usize| (0..8).fold(0, |acc, j| acc | bit(start + j) << j);
            let mut m = [0u8; 14];
            for n in 0..7 {
                m[n] = pack(56 + 8 * n);
                m[7 + n] = pack(8 * n);
            }
            let mut mask = KT1_MASK;
            mask[4] = parity_bits(&seed[..8]);
            mask[10] = parity_bits(&seed[8..]);
            let x: [u8; 14] = core::array::from_fn(|i| m[i] ^ mask[i]);
            core::array::from_fn(|k| x[(k + 7) % 14] << 5 | x[(k + 6) % 14] >> 3)
        }
        for seed in [
            SEED,
            [0xFF; 16],
            core::array::from_fn(|i| (i as u8).wrapping_mul(0x9D) ^ 0x5A),
            core::array::from_fn(|i| (0x80u8 >> (i % 8)) ^ (i as u8)),
        ] {
            assert_eq!(key_transfer1(&seed), reference(&seed));
        }
    }

    #[test]
    fn mask_expansion_and_payload_xor() {
        let d = Descrambler::new(&SEED);
        // xor_seed(&SEED) = C3 FC FA 73 in the order {0, 0, 3, 1, 0, 2, 1, 2}.
        assert_eq!(d.mask, [0xC3, 0xC3, 0x73, 0xFC, 0xC3, 0xFA, 0xFC, 0xFA]);
        let mut p = [0u8; PACKET];
        p[..4].copy_from_slice(&[0x47, 0x01, 0x02, 0x03]);
        d.packet(&mut p);
        assert_eq!(&p[..4], &[0x47, 0x01, 0x02, 0x03]);
        for n in 0..23 {
            assert_eq!(&p[4 + 8 * n..12 + 8 * n], &d.mask, "block {n}");
        }
    }

    #[test]
    fn descrambling_twice_restores_the_packet() {
        let d = Descrambler::new(&[0x5A; 16]);
        let mut p = [0u8; PACKET];
        for (i, b) in p.iter_mut().enumerate() {
            *b = i as u8;
        }
        let original = p;
        d.packet(&mut p);
        assert_ne!(p, original);
        d.packet(&mut p);
        assert_eq!(p, original);
    }

    #[test]
    fn only_version_0x11_has_a_scheme() {
        assert_eq!(Scheme::for_version(0x11), Some(Scheme::Xor));
        for v in (0..=0x1F).filter(|&v| v != 0x11) {
            assert_eq!(Scheme::for_version(v), None, "version {v:#x}");
        }
    }
}
