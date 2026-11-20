// SPDX-License-Identifier: GPL-2.0

//! Episodes of a repeating fault, for the kernel log: what a fault source finds is gathered into
//! episodes, and each episode is logged when it ends and at doubling ages while it lasts, with
//! lines about episodes in close succession spaced at doubling intervals. A persistent or
//! recurring fault therefore leaves a few lines instead of flooding the log, and an isolated one
//! always gets a line of its own.

use core::fmt;

/// What one look at a fault source found, and what an episode holds of it.
pub(crate) trait Tally: Copy + fmt::Display {
    /// Takes in what a later look found.
    fn add(&mut self, later: &Self);
}

/// Quiet time after which an episode ends, in microseconds. Findings that recur within it
/// belong to the same episode, so a fault that comes and goes is logged as one episode rather
/// than once per gap.
pub(crate) const QUIET_US: u64 = 1_000_000;

/// Age of a running episode at its first report, in microseconds; each later report comes at
/// twice the age of the one before.
const FIRST_REPORT_US: u64 = 1_000_000;

/// Gap before an episode, after the end of the one before, that makes it isolated, in
/// microseconds; also the shortest time between two lines about episodes that are not. An
/// isolated episode, the kind the log is for, always gets a line of its own. Episodes closer
/// together share lines, and the time between those doubles with each line, so that a fault that
/// keeps recurring just past the quiet time is not logged once per episode.
const LINE_INTERVAL_US: u64 = 60_000_000;

/// Longest time between two lines about episodes that are not isolated, in microseconds, so that
/// what a dense run left gathered is logged within an hour, or with the end of an episode that is
/// running then.
const MAX_LINE_INTERVAL_US: u64 = 3_600_000_000;

/// One episode of a fault, as logged.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Episode<T> {
    pub(crate) start_us: u64,
    /// The last look that found something.
    pub(crate) last_us: u64,
    pub(crate) tally: T,
}

/// Episodes that ended without a line of their own.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Gathered<T> {
    pub(crate) episodes: u32,
    /// The last look of the first and of the last of them.
    pub(crate) first_us: u64,
    pub(crate) last_us: u64,
    /// The sum of their tallies; `None` exactly when `episodes` is 0.
    pub(crate) tally: Option<T>,
}

impl<T: Tally> Gathered<T> {
    const fn empty() -> Self {
        Gathered {
            episodes: 0,
            first_us: 0,
            last_us: 0,
            tally: None,
        }
    }

    fn add(&mut self, e: &Episode<T>) {
        match &mut self.tally {
            None => {
                self.first_us = e.last_us;
                self.tally = Some(e.tally);
            }
            Some(t) => t.add(&e.tally),
        }
        self.episodes += 1;
        self.last_us = e.last_us;
    }
}

/// What to log about a fault source.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Report<T> {
    /// An episode is still going on.
    Ongoing(Episode<T>),
    /// An episode ended, with the ones gathered since the previous line (possibly none).
    Ended(Episode<T>, Gathered<T>),
    /// Episodes gathered since the previous line, logged once their line was due.
    Gathered(Gathered<T>),
}

impl<T: Tally> Report<T> {
    /// The text of the report, logged at `now_us` (the clock of the looks).
    pub(crate) fn line(&self, now_us: u64) -> Line<'_, T> {
        Line {
            report: self,
            now_us,
        }
    }

    /// Whether `f` holds for the tally of the report's episode or for the gathered one.
    pub(crate) fn any(&self, f: impl Fn(&T) -> bool) -> bool {
        let gathered = |g: &Gathered<T>| g.tally.as_ref().is_some_and(&f);
        match self {
            Report::Ongoing(e) => f(&e.tally),
            Report::Ended(e, g) => f(&e.tally) || gathered(g),
            Report::Gathered(g) => gathered(g),
        }
    }
}

/// A report as text. Times are only as fine as the looks at the source.
pub(crate) struct Line<'a, T> {
    report: &'a Report<T>,
    now_us: u64,
}

impl<T: Tally> Line<'_, T> {
    fn gathered(&self, f: &mut fmt::Formatter<'_>, g: &Gathered<T>) -> fmt::Result {
        write!(f, "{} episodes", g.episodes)?;
        if let Some(t) = &g.tally {
            write!(f, " ({})", t)?;
        }
        let ago_s = |at: u64| self.now_us.saturating_sub(at) / 1_000_000;
        write!(
            f,
            ", ended {} to {} s ago",
            ago_s(g.first_us),
            ago_s(g.last_us)
        )
    }
}

impl<T: Tally> fmt::Display for Line<'_, T> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self.report {
            Report::Ongoing(e) => write!(
                f,
                "{}, for {} s and still going on",
                e.tally,
                (e.last_us - e.start_us) / 1_000_000
            ),
            Report::Ended(e, g) => {
                write!(f, "{}", e.tally)?;
                if e.last_us > e.start_us {
                    write!(f, " over {} ms", (e.last_us - e.start_us) / 1000)?;
                }
                if g.episodes != 0 {
                    f.write_str("; not logged before it: ")?;
                    self.gathered(f, g)?;
                }
                Ok(())
            }
            Report::Gathered(g) => {
                f.write_str("not logged yet: ")?;
                self.gathered(f, g)
            }
        }
    }
}

/// Gathers the findings of one fault source into episodes for the log: a line when an episode
/// ends, and while it lasts one after 1, 2, 4, ... seconds. Lines about episodes that are not
/// isolated ([`LINE_INTERVAL_US`]), whether they end or go on, come no sooner than the line
/// interval allows, with what was gathered meanwhile.
#[derive(Debug)]
pub(crate) struct Episodes<T> {
    current: Option<Episode<T>>,
    /// When `current` is reported next while it lasts.
    next_report_us: u64,
    /// The last look of the episode that ended last.
    last_end_us: Option<u64>,
    /// When the next line about an episode that is not isolated may come, the time between such
    /// lines, and what was gathered since the last line.
    next_line_us: u64,
    line_interval_us: u64,
    gathered: Gathered<T>,
}

impl<T: Tally> Episodes<T> {
    pub(crate) const fn new() -> Self {
        Episodes {
            current: None,
            next_report_us: 0,
            last_end_us: None,
            next_line_us: 0,
            line_interval_us: LINE_INTERVAL_US,
            gathered: Gathered::empty(),
        }
    }

    /// Takes what one look at the source found at `now_us` and returns what to log, if anything.
    /// `now_us` does not go back between calls.
    pub(crate) fn observe(&mut self, now_us: u64, found: Option<T>) -> Option<Report<T>> {
        match found {
            Some(f) => {
                // An episode that starts here has nothing to report yet.
                let e = self.extend(now_us, f)?;
                if now_us < self.next_report_us {
                    return None;
                }
                // The next report is at the first doubled age past this one, also when a sparse
                // episode was only seen again well after a report was due.
                while self.next_report_us <= now_us {
                    self.next_report_us = e.start_us + 2 * (self.next_report_us - e.start_us);
                }
                if !self.isolated(&e) {
                    if now_us < self.next_line_us {
                        return None;
                    }
                    self.widen_lines();
                }
                self.next_line_us = now_us + self.line_interval_us;
                Some(Report::Ongoing(e))
            }
            None => match self.current {
                Some(e) if now_us >= e.last_us + QUIET_US => {
                    self.current = None;
                    let isolated = self.isolated(&e);
                    self.last_end_us = Some(e.last_us);
                    if isolated {
                        self.line_interval_us = LINE_INTERVAL_US;
                    } else if now_us < self.next_line_us {
                        self.gathered.add(&e);
                        return None;
                    } else {
                        self.widen_lines();
                    }
                    self.next_line_us = now_us + self.line_interval_us;
                    Some(Report::Ended(e, self.take_gathered()))
                }
                None if self.gathered.episodes != 0 && now_us >= self.next_line_us => {
                    self.widen_lines();
                    self.next_line_us = now_us + self.line_interval_us;
                    Some(Report::Gathered(self.take_gathered()))
                }
                _ => None,
            },
        }
    }

    /// Nobody looks at the source any more (its device closes, it is retuned): ends a running
    /// episode at once and returns it with everything gathered, whatever the line interval says;
    /// `Gathered` alone if only gathered episodes are left; `None` if there is nothing.
    pub(crate) fn close(&mut self, now_us: u64) -> Option<Report<T>> {
        let report = match self.current.take() {
            Some(e) => {
                if self.isolated(&e) {
                    self.line_interval_us = LINE_INTERVAL_US;
                } else {
                    self.widen_lines();
                }
                self.last_end_us = Some(e.last_us);
                Report::Ended(e, self.take_gathered())
            }
            None if self.gathered.episodes != 0 => {
                self.widen_lines();
                Report::Gathered(self.take_gathered())
            }
            None => return None,
        };
        self.next_line_us = now_us + self.line_interval_us;
        Some(report)
    }

    /// Adds a finding at `now_us` to the running episode and returns the episode, or starts one
    /// with it and returns `None`.
    fn extend(&mut self, now_us: u64, found: T) -> Option<Episode<T>> {
        match &mut self.current {
            Some(e) => {
                e.last_us = now_us;
                e.tally.add(&found);
                Some(*e)
            }
            None => {
                self.current = Some(Episode {
                    start_us: now_us,
                    last_us: now_us,
                    tally: found,
                });
                self.next_report_us = now_us + FIRST_REPORT_US;
                None
            }
        }
    }

    fn take_gathered(&mut self) -> Gathered<T> {
        core::mem::replace(&mut self.gathered, Gathered::empty())
    }

    /// Doubles the time to the line after the next one, up to [`MAX_LINE_INTERVAL_US`].
    fn widen_lines(&mut self) {
        self.line_interval_us = (2 * self.line_interval_us).min(MAX_LINE_INTERVAL_US);
    }

    /// Whether `e` began at least the line interval after the previous episode ended.
    fn isolated(&self, e: &Episode<T>) -> bool {
        match self.last_end_us {
            None => true,
            Some(end) => e.start_us >= end + LINE_INTERVAL_US,
        }
    }
}

/// A fault source: what was found since the last look, and its episodes.
#[derive(Debug)]
pub(crate) struct Source<T> {
    found: Option<T>,
    episodes: Episodes<T>,
}

impl<T: Tally> Source<T> {
    pub(crate) const fn new() -> Self {
        Source {
            found: None,
            episodes: Episodes::new(),
        }
    }

    /// Records a finding for the next look.
    pub(crate) fn note(&mut self, t: T) {
        match &mut self.found {
            Some(found) => found.add(&t),
            None => self.found = Some(t),
        }
    }

    /// Looks at the source at `now_us`: takes what was noted since the last look into its
    /// episodes and returns what to log.
    pub(crate) fn look(&mut self, now_us: u64) -> Option<Report<T>> {
        let found = self.found.take();
        self.episodes.observe(now_us, found)
    }

    /// Ends the source's episodes ([`Episodes::close`]); a finding noted since the last look is
    /// part of them.
    pub(crate) fn close(&mut self, now_us: u64) -> Option<Report<T>> {
        if let Some(found) = self.found.take() {
            self.episodes.extend(now_us, found);
        }
        self.episodes.close(now_us)
    }
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;
    use std::format;
    use std::string::String;

    /// A tally for the tests: a count and a flag that any finding can set.
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    struct Count {
        n: u64,
        flag: bool,
    }

    impl Tally for Count {
        fn add(&mut self, later: &Self) {
            self.n += later.n;
            self.flag |= later.flag;
        }
    }

    impl fmt::Display for Count {
        fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
            write!(f, "{} things", self.n)?;
            if self.flag {
                f.write_str(" flagged")?;
            }
            Ok(())
        }
    }

    fn found(n: u64, flag: bool) -> Option<Count> {
        Some(Count { n, flag })
    }

    fn count(n: u64) -> Count {
        Count { n, flag: false }
    }

    fn text(r: &Report<Count>, now: u64) -> String {
        format!("{}", r.line(now))
    }

    const POLL: u64 = 50_000;

    /// Feeds an episode of `looks` looks with one finding each, starting at `start`, and then
    /// quiet looks until it is logged or gathered; returns the end report and the time.
    fn burst(e: &mut Episodes<Count>, start: u64, looks: u64) -> (Option<Report<Count>>, u64) {
        for n in 0..looks {
            assert_eq!(e.observe(start + n * POLL, found(1, false)), None);
        }
        let end = start + (looks - 1) * POLL + QUIET_US;
        assert_eq!(e.observe(end - 1, None), None);
        (e.observe(end, None), end)
    }

    /// The count of a report, gathered episodes included.
    fn total(r: &Report<Count>) -> u64 {
        let g = |g: &Gathered<Count>| g.tally.map_or(0, |t| t.n);
        match r {
            Report::Ongoing(e) => e.tally.n,
            Report::Ended(e, gathered) => e.tally.n + g(gathered),
            Report::Gathered(gathered) => g(gathered),
        }
    }

    #[test]
    fn a_burst_is_reported_once_after_the_quiet_time() {
        let mut e = Episodes::new();
        // 200 ms of findings, as in a short loss of the signal.
        let (r, end) = burst(&mut e, 10_000_000, 5);
        assert_eq!(
            r,
            Some(Report::Ended(
                Episode {
                    start_us: 10_000_000,
                    last_us: 10_000_000 + 4 * POLL,
                    tally: count(5),
                },
                Gathered::empty()
            ))
        );
        // Over: nothing more until the next one.
        for n in 1..2000 {
            assert_eq!(e.observe(end + n * POLL, None), None);
        }
    }

    #[test]
    fn recurrences_within_the_quiet_time_join_the_episode() {
        let mut e = Episodes::new();
        assert_eq!(e.observe(0, found(1, false)), None);
        assert_eq!(e.observe(QUIET_US - 1, found(2, true)), None);
        let Some(Report::Ended(ep, _)) = e.observe(2 * QUIET_US - 1, None) else {
            panic!("ended");
        };
        assert_eq!(
            (ep.tally, ep.last_us - ep.start_us),
            (Count { n: 3, flag: true }, QUIET_US - 1)
        );
    }

    #[test]
    fn a_persistent_fault_is_reported_at_doubling_ages() {
        let mut e = Episodes::new();
        let mut ages = Durations::default();
        let mut now = 0;
        while now <= 10 * FIRST_REPORT_US {
            if let Some(r) = e.observe(now, found(1, false)) {
                let Report::Ongoing(ep) = r else {
                    panic!("{r:?}");
                };
                ages.push(ep.last_us - ep.start_us);
            }
            now += POLL;
        }
        assert_eq!(ages.as_slice(), &[1, 2, 4, 8].map(|n| n * FIRST_REPORT_US));
        let Some(Report::Ended(ep, _)) = e.observe(now + QUIET_US, None) else {
            panic!("ended");
        };
        assert_eq!(ep.tally.n, 201);
    }

    #[test]
    fn a_sparse_episode_is_reported_at_the_next_doubled_age() {
        let mut e = Episodes::new();
        let s = FIRST_REPORT_US;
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
    fn isolated_episodes_each_get_a_line() {
        let mut e = Episodes::new();
        let mut start = 0;
        for _ in 0..5 {
            let (r, end) = burst(&mut e, start, 4);
            assert!(
                matches!(r, Some(Report::Ended(_, g)) if g == Gathered::empty()),
                "{r:?}"
            );
            // A quarter of an hour apart, like the background losses of a channel.
            start = end + 15 * 60_000_000;
        }
    }

    #[test]
    fn recurring_episodes_share_lines_at_doubling_intervals() {
        let mut e = Episodes::new();
        // An episode every 1.5 s for an hour.
        let mut lines = Durations::default();
        let mut start = 0;
        let mut sum = 0;
        let mut logged = 0;
        while start < 3_600_000_000 {
            let (r, end) = burst(&mut e, start, 2);
            sum += 2;
            match r {
                Some(r @ Report::Ended(..)) => {
                    lines.push(end);
                    logged += total(&r);
                }
                None => {}
                Some(r) => panic!("{r:?}"),
            }
            start = end + QUIET_US / 2;
        }
        // Each line comes at the first episode end after twice the time between the two before:
        // 1, 2, 4, 8 and 16 minutes (one episode takes 1.55 s).
        let at = lines.as_slice();
        assert_eq!(at.len(), 6, "{at:?}");
        for n in 1..at.len() {
            let interval = (1 << (n - 1)) * LINE_INTERVAL_US;
            let gap = at[n] - at[n - 1];
            assert!(
                gap >= interval && gap < interval + 2 * QUIET_US,
                "line {n}: {gap}"
            );
        }
        // Once it stops, what is left is logged when its line is due, and nothing is lost.
        let mut now = start;
        let rest = loop {
            now += POLL;
            if let Some(r) = e.observe(now, None) {
                assert!(matches!(r, Report::Gathered(_)), "{r:?}");
                break total(&r);
            }
        };
        assert_eq!(logged + rest, sum);
        // The interval starts small again after a line with nothing gathered.
        let (r, end) = burst(&mut e, now + 64 * LINE_INTERVAL_US, 1);
        assert!(matches!(r, Some(Report::Ended(_, g)) if g.episodes == 0));
        let (r, end) = burst(&mut e, end + LINE_INTERVAL_US, 1);
        assert!(
            matches!(r, Some(Report::Ended(_, g)) if g.episodes == 0),
            "{r:?}"
        );
        let (r, _) = burst(&mut e, end + QUIET_US, 1);
        assert_eq!(r, None);
    }

    #[test]
    fn isolated_episodes_after_a_dense_run_get_their_own_lines() {
        let mut e = Episodes::new();
        // An hour of an episode every 1.5 s pushes the line interval up.
        let mut start = 0;
        while start < 3_600_000_000 {
            let (_, end) = burst(&mut e, start, 2);
            start = end + QUIET_US / 2;
        }
        // Then one every ten minutes: each is isolated and has a line, the first one with what
        // was still gathered.
        let mut gathered = 0;
        for _ in 0..6 {
            start += 10 * 60_000_000;
            let (r, end) = burst(&mut e, start, 4);
            let Some(Report::Ended(ep, g)) = r else {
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
        let mut e = Episodes::new();
        // Findings for 1.2 s, then 1.5 s of quiet, for an hour.
        let mut lines = 0;
        let mut seen = 0;
        let mut now = 0;
        let mut since = 0;
        while now < 3_600_000_000 {
            let on = now - since < 1_200_000;
            if !on && now - since >= 1_200_000 + QUIET_US + 500_000 {
                since = now;
                continue;
            }
            match e.observe(now, if on { found(1, false) } else { None }) {
                Some(Report::Ongoing(ep)) => {
                    lines += 1;
                    seen = seen.max(ep.tally.n);
                }
                Some(Report::Ended(..)) | Some(Report::Gathered(_)) => lines += 1,
                None => {}
            }
            now += POLL;
        }
        assert!(seen > 0);
        assert!(lines <= 16, "{lines} lines");
    }

    #[test]
    fn gathered_episodes_keep_their_count_times_and_tallies() {
        let mut e = Episodes::new();
        let (r, end) = burst(&mut e, 0, 1);
        assert!(matches!(r, Some(Report::Ended(..))));
        // Two more within the line interval, one of them flagged.
        let s1 = end + QUIET_US;
        assert_eq!(e.observe(s1, found(3, true)), None);
        assert_eq!(e.observe(s1 + QUIET_US, None), None);
        let s2 = s1 + 3 * QUIET_US;
        assert_eq!(e.observe(s2, found(4, false)), None);
        assert_eq!(e.observe(s2 + QUIET_US, None), None);
        let mut now = s2 + QUIET_US;
        let g = loop {
            now += POLL;
            if let Some(r) = e.observe(now, None) {
                let Report::Gathered(g) = r else {
                    panic!("{r:?}");
                };
                break g;
            }
        };
        assert_eq!(
            g,
            Gathered {
                episodes: 2,
                first_us: s1,
                last_us: s2,
                tally: Some(Count { n: 7, flag: true }),
            }
        );
        assert!(now >= end + LINE_INTERVAL_US);
    }

    #[test]
    fn a_day_of_close_episodes_stays_within_a_few_dozen_lines() {
        let mut e = Episodes::new();
        // 100 ms of findings every 50 s, looked at every 50 ms, gaps included.
        let mut lines = 0;
        let mut sum = 0;
        let mut now = 0;
        while now < 24 * 3_600_000_000 {
            let on = now % 50_000_000 < 100_000;
            match e.observe(now, if on { found(1, false) } else { None }) {
                Some(Report::Ongoing(_)) => panic!("100 ms episodes"),
                Some(r) => {
                    lines += 1;
                    sum += total(&r);
                }
                None => {}
            }
            now += POLL;
        }
        // 1, 2, 4, ... 32 minutes apart, then hourly.
        assert!((24..=32).contains(&lines), "{lines} lines");
        // Nothing is lost but what is still gathered at the end of the day.
        assert!(sum >= 2 * (24 * 3600 / 50 - 72), "{sum} findings");
    }

    #[test]
    fn close_ends_a_running_episode_at_once() {
        let mut e = Episodes::new();
        assert_eq!(e.observe(0, found(1, false)), None);
        assert_eq!(e.observe(POLL, found(2, false)), None);
        assert_eq!(
            e.close(2 * POLL),
            Some(Report::Ended(
                Episode {
                    start_us: 0,
                    last_us: POLL,
                    tally: count(3),
                },
                Gathered::empty()
            ))
        );
        assert_eq!(e.close(3 * POLL), None);
        for n in 3..100 {
            assert_eq!(e.observe(n * POLL, None), None);
        }
    }

    #[test]
    fn close_logs_what_is_gathered_whatever_the_line_interval_says() {
        let mut e = Episodes::new();
        let (_, end) = burst(&mut e, 0, 1);
        // Gathered: too close to the first one for a line of its own.
        let (r, end) = burst(&mut e, end + QUIET_US, 2);
        assert_eq!(r, None);
        // A running episode takes the gathered one with it.
        let start = end + QUIET_US;
        assert_eq!(e.observe(start, found(5, true)), None);
        let Some(Report::Ended(ep, g)) = e.close(start + POLL) else {
            panic!("ended");
        };
        assert_eq!(ep.tally, Count { n: 5, flag: true });
        assert_eq!((g.episodes, g.tally), (1, Some(count(2))));

        // Gathered episodes alone.
        let mut e = Episodes::new();
        let (_, end) = burst(&mut e, 0, 1);
        let (r, end) = burst(&mut e, end + QUIET_US, 3);
        assert_eq!(r, None);
        let Some(Report::Gathered(g)) = e.close(end + POLL) else {
            panic!("gathered");
        };
        assert_eq!((g.episodes, g.tally), (1, Some(count(3))));
        assert_eq!(e.close(end + 2 * POLL), None);
    }

    #[test]
    fn a_source_sums_its_notes_between_looks() {
        let mut s = Source::new();
        assert_eq!(s.look(0), None);
        s.note(count(1));
        s.note(Count { n: 2, flag: true });
        assert_eq!(s.look(POLL), None);
        assert_eq!(s.look(2 * POLL), None);
        s.note(count(4));
        assert_eq!(s.look(3 * POLL), None);
        assert_eq!(
            s.look(3 * POLL + QUIET_US),
            Some(Report::Ended(
                Episode {
                    start_us: POLL,
                    last_us: 3 * POLL,
                    tally: Count { n: 7, flag: true },
                },
                Gathered::empty()
            ))
        );
    }

    #[test]
    fn closing_a_source_includes_what_was_noted_since_the_last_look() {
        let mut s = Source::new();
        s.note(count(1));
        assert_eq!(s.look(0), None);
        s.note(count(2));
        assert_eq!(
            s.close(POLL),
            Some(Report::Ended(
                Episode {
                    start_us: 0,
                    last_us: POLL,
                    tally: count(3),
                },
                Gathered::empty()
            ))
        );
        // A note that no look has seen is an episode of its own.
        s.note(count(6));
        assert_eq!(
            s.close(2 * POLL),
            Some(Report::Ended(
                Episode {
                    start_us: 2 * POLL,
                    last_us: 2 * POLL,
                    tally: count(6),
                },
                Gathered::empty()
            ))
        );
        assert_eq!(s.close(3 * POLL), None);
    }

    #[test]
    fn any_looks_at_the_episode_and_at_what_was_gathered() {
        let big = |t: &Count| t.n > 10;
        let e = |n| Episode {
            start_us: 0,
            last_us: 0,
            tally: count(n),
        };
        let g = |n| Gathered {
            episodes: 1,
            first_us: 0,
            last_us: 0,
            tally: Some(count(n)),
        };
        assert!(Report::Ongoing(e(11)).any(big));
        assert!(!Report::Ongoing(e(10)).any(big));
        assert!(Report::Ended(e(11), Gathered::empty()).any(big));
        assert!(!Report::Ended(e(1), Gathered::empty()).any(big));
        assert!(Report::Ended(e(1), g(20)).any(big));
        assert!(Report::Ended(e(20), g(1)).any(big));
        assert!(!Report::Ended(e(1), g(2)).any(big));
        assert!(Report::Gathered(g(20)).any(big));
        assert!(!Report::Gathered(g(2)).any(big));
    }

    #[test]
    fn lines_read_as_documented() {
        let e = Episode {
            start_us: 1_000_000,
            last_us: 3_500_000,
            tally: Count { n: 12, flag: true },
        };
        assert_eq!(
            text(&Report::Ongoing(e), 4_000_000),
            "12 things flagged, for 2 s and still going on"
        );
        assert_eq!(
            text(&Report::Ended(e, Gathered::empty()), 4_500_000),
            "12 things flagged over 2500 ms"
        );
        // One look only: no duration.
        let single = Episode {
            start_us: 7,
            last_us: 7,
            tally: count(1),
        };
        assert_eq!(
            text(&Report::Ended(single, Gathered::empty()), 1_000_007),
            "1 things"
        );
        let g = Gathered {
            episodes: 3,
            first_us: 10_000_000,
            last_us: 50_000_000,
            tally: Some(count(9)),
        };
        assert_eq!(
            text(&Report::Ended(e, g), 70_000_000),
            "12 things flagged over 2500 ms; not logged before it: 3 episodes (9 things), ended \
             60 to 20 s ago"
        );
        assert_eq!(
            text(&Report::Gathered(g), 70_000_000),
            "not logged yet: 3 episodes (9 things), ended 60 to 20 s ago"
        );
        // A clock that has not moved past the episodes says 0 s.
        assert_eq!(
            text(&Report::Gathered(g), 0),
            "not logged yet: 3 episodes (9 things), ended 0 to 0 s ago"
        );
    }
}
