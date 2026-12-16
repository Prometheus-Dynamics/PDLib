//! Phoenix 6-style timestamped `Signal<T>` with per-signal chainable `.refresh()`,
//! rich freshness / age / updated-since-last-read tracking, fail-loud `require*()` reads,
//! bounded history, and optional batched `Signal::refresh_all`.

use crate::types::ValueType;
use crate::value::Value;
use std::collections::VecDeque;
use std::sync::atomic::{AtomicBool, AtomicU8, AtomicU64, Ordering};
use std::sync::{Arc, OnceLock, RwLock};
use std::time::{Duration, Instant};
use thiserror::Error;

/// Default history capacity retained per signal.
pub const DEFAULT_HISTORY: usize = 32;

/// Default staleness threshold before a signal reports [`SignalStatus::Stale`].
pub const DEFAULT_STALE_TIMEOUT: Duration = Duration::from_millis(250);

const FLAG_HAS_REFRESHED: u8 = 1 << 0;
const FLAG_UPDATED: u8 = 1 << 1;
const FLAG_HAS_SAMPLE: u8 = 1 << 2;

/// Health/freshness status of a [`Signal`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum SignalStatus {
    /// Fresh sample available and source is connected.
    Ok,
    /// A sample was previously received, but it is older than the staleness timeout.
    Stale,
    /// Underlying endpoint/session is disconnected.
    Disconnected,
    /// No sample has arrived yet.
    #[default]
    NotAvailable,
}

/// Fail-loud error returned by checked [`Signal::require`] and typed `require_*` reads.
#[derive(Clone, Debug, PartialEq, Error)]
pub enum SignalError {
    /// No sample has ever arrived on this signal.
    #[error("signal '{signal}' has no sample yet")]
    Missing { signal: String },

    /// The latest sample is older than the allowed freshness window.
    #[error("signal '{signal}' is stale (age {age_s:.3}s > max {max_age_s:.3}s)")]
    Stale {
        signal: String,
        age_s: f64,
        max_age_s: f64,
    },

    /// The backing target endpoint is currently disconnected.
    #[error("signal '{signal}' source is disconnected")]
    Disconnected { signal: String },

    /// A dynamic port value could not be converted to the requested type.
    #[error("signal '{signal}' type mismatch: expected {expected}, got {actual:?}")]
    TypeMismatch {
        signal: String,
        expected: &'static str,
        actual: ValueType,
    },
}

/// One timestamped sample stored in a [`Signal`]'s cache or history.
#[derive(Clone, Debug, PartialEq)]
pub struct Sample<T> {
    /// Sample payload.
    pub value: T,
    /// Hardware / clock-synced sample timestamp in nanoseconds.
    pub timestamp_ns: u64,
    /// Local monotonic reception timestamp in nanoseconds.
    pub received_ns: u64,
    /// Monotonically increasing update sequence number (starts at 1).
    pub generation: u64,
}

/// Monotonic process-local nanosecond clock for reception timestamps and age calculations.
#[inline]
#[must_use]
pub fn monotonic_now_ns() -> u64 {
    static START: OnceLock<Instant> = OnceLock::new();
    let start = START.get_or_init(Instant::now);
    u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX)
}

#[derive(Debug)]
struct SlotInner<T> {
    history: VecDeque<Sample<T>>,
    max_history: usize,
    generation: u64,
}

/// Shared backing store for a [`Signal<T>`], updated by the Orion worker thread or simulator.
#[derive(Debug)]
pub struct SignalSlot<T> {
    inner: RwLock<SlotInner<T>>,
    stale_timeout: Duration,
    stale_timeout_ns: u64,
    generation: AtomicU64,
    timestamp_ns: AtomicU64,
    received_ns: AtomicU64,
    connected: AtomicBool,
}

impl<T: Clone> SignalSlot<T> {
    /// Create a new empty signal slot.
    #[must_use]
    pub fn new(max_history: usize, stale_timeout: Duration) -> Self {
        let cap = max_history.max(1);
        Self {
            inner: RwLock::new(SlotInner {
                history: VecDeque::new(),
                max_history: cap,
                generation: 0,
            }),
            stale_timeout,
            stale_timeout_ns: u64::try_from(stale_timeout.as_nanos()).unwrap_or(u64::MAX),
            generation: AtomicU64::new(0),
            timestamp_ns: AtomicU64::new(0),
            received_ns: AtomicU64::new(0),
            connected: AtomicBool::new(true),
        }
    }

    /// Push a new sample into this slot.
    pub fn publish(&self, value: T, timestamp_ns: u64) {
        self.publish_at(value, timestamp_ns, monotonic_now_ns());
    }

    /// Push a new sample using a pre-captured local monotonic reception timestamp.
    pub fn publish_at(&self, value: T, timestamp_ns: u64, received_ns: u64) {
        let ts = if timestamp_ns == 0 {
            received_ns
        } else {
            timestamp_ns
        };
        if let Ok(mut guard) = self.inner.write() {
            let next_gen = guard.generation.saturating_add(1);
            guard.generation = next_gen;
            if guard.history.len() >= guard.max_history {
                guard.history.pop_front();
            }
            guard.history.push_back(Sample {
                value,
                timestamp_ns: ts,
                received_ns,
                generation: next_gen,
            });
            self.timestamp_ns.store(ts, Ordering::Relaxed);
            self.received_ns.store(received_ns, Ordering::Relaxed);
            self.connected.store(true, Ordering::Relaxed);
            self.generation.store(next_gen, Ordering::Release);
        }
    }

    /// Push a new sample by reusing the oldest evicted ring entry's heap capacity in place.
    ///
    /// Once the ring buffer reaches `max_history`, steady-state publishes for heap-backed
    /// types (`Vec<TagDetection>`, `PoseEstimate`, `Value`) perform zero heap allocations.
    pub fn publish_reuse(&self, timestamp_ns: u64, fill: impl FnOnce(&mut T))
    where
        T: Default,
    {
        self.publish_reuse_at(timestamp_ns, monotonic_now_ns(), fill);
    }

    /// Push a new sample reusing ring capacity with a pre-captured `received_ns`.
    pub fn publish_reuse_at(&self, timestamp_ns: u64, received_ns: u64, fill: impl FnOnce(&mut T))
    where
        T: Default,
    {
        let ts = if timestamp_ns == 0 {
            received_ns
        } else {
            timestamp_ns
        };
        if let Ok(mut guard) = self.inner.write() {
            let next_gen = guard.generation.saturating_add(1);
            guard.generation = next_gen;
            let mut sample = if guard.history.len() >= guard.max_history {
                guard.history.pop_front().unwrap_or_else(|| Sample {
                    value: T::default(),
                    timestamp_ns: ts,
                    received_ns,
                    generation: next_gen,
                })
            } else {
                Sample {
                    value: T::default(),
                    timestamp_ns: ts,
                    received_ns,
                    generation: next_gen,
                }
            };
            fill(&mut sample.value);
            sample.timestamp_ns = ts;
            sample.received_ns = received_ns;
            sample.generation = next_gen;
            guard.history.push_back(sample);
            self.timestamp_ns.store(ts, Ordering::Relaxed);
            self.received_ns.store(received_ns, Ordering::Relaxed);
            self.connected.store(true, Ordering::Relaxed);
            self.generation.store(next_gen, Ordering::Release);
        }
    }

    /// Conditionally push a sample reusing ring capacity, avoiding any extra read lock when
    /// `force` is true or when `timestamp_ns` strictly advances past the cached latest timestamp.
    pub fn publish_reuse_if_at(
        &self,
        timestamp_ns: u64,
        received_ns: u64,
        force: bool,
        same_as_prev: impl FnOnce(&T) -> bool,
        fill: impl FnOnce(&mut T),
    ) -> bool
    where
        T: Default,
    {
        if !force && self.generation.load(Ordering::Acquire) > 0 {
            let prev_ts = self.timestamp_ns.load(Ordering::Relaxed);
            if timestamp_ns == 0 || timestamp_ns <= prev_ts {
                let unchanged = self
                    .inner
                    .read()
                    .ok()
                    .and_then(|g| g.history.back().map(|p| same_as_prev(&p.value)))
                    .unwrap_or(false);
                if unchanged {
                    return false;
                }
            }
        }
        self.publish_reuse_at(timestamp_ns, received_ns, fill);
        true
    }

    /// Mark the backing connection status.
    pub fn set_connected(&self, connected: bool) {
        self.connected.store(connected, Ordering::Release);
    }

    /// True if the backing connection is up.
    #[inline]
    #[must_use]
    pub fn is_connected(&self) -> bool {
        self.connected.load(Ordering::Acquire)
    }

    /// Default staleness threshold configured for this slot.
    #[inline]
    #[must_use]
    pub const fn stale_timeout(&self) -> Duration {
        self.stale_timeout
    }

    /// Default staleness threshold in nanoseconds.
    #[inline]
    #[must_use]
    pub const fn stale_timeout_ns(&self) -> u64 {
        self.stale_timeout_ns
    }

    /// Borrow the latest sample without cloning under a brief read lock.
    #[inline]
    pub fn with_latest<R>(&self, f: impl FnOnce(Option<&Sample<T>>, bool) -> R) -> R {
        let connected = self.connected.load(Ordering::Acquire);
        if self.generation.load(Ordering::Acquire) == 0 {
            return f(None, connected);
        }
        let Ok(guard) = self.inner.read() else {
            return f(None, connected);
        };
        f(guard.history.back(), connected)
    }

    /// Read the latest sample snapshot.
    #[must_use]
    pub fn latest(&self) -> Option<Sample<T>> {
        if self.generation.load(Ordering::Acquire) == 0 {
            return None;
        }
        self.inner
            .read()
            .ok()
            .and_then(|g| g.history.back().cloned())
    }

    /// Read bounded sample history (oldest to newest).
    #[must_use]
    pub fn history(&self) -> Vec<Sample<T>> {
        self.inner
            .read()
            .map(|g| g.history.iter().cloned().collect())
            .unwrap_or_default()
    }

    /// Compute current [`SignalStatus`] using `max_age` and a pre-captured `now_ns` (lock-free).
    #[inline]
    #[must_use]
    pub fn status_within_at(&self, max_age_ns: u64, now_ns: u64) -> SignalStatus {
        if !self.connected.load(Ordering::Acquire) {
            return SignalStatus::Disconnected;
        }
        if self.generation.load(Ordering::Acquire) == 0 {
            return SignalStatus::NotAvailable;
        }
        let received_ns = self.received_ns.load(Ordering::Relaxed);
        let age_ns = now_ns.saturating_sub(received_ns);
        if age_ns > max_age_ns {
            SignalStatus::Stale
        } else {
            SignalStatus::Ok
        }
    }

    /// Compute current [`SignalStatus`] using `max_age` (lock-free).
    #[inline]
    #[must_use]
    pub fn status_within(&self, max_age: Duration) -> SignalStatus {
        let max_ns = u64::try_from(max_age.as_nanos()).unwrap_or(u64::MAX);
        self.status_within_at(max_ns, monotonic_now_ns())
    }

    /// Compute current [`SignalStatus`] with the default staleness threshold (lock-free).
    #[inline]
    #[must_use]
    pub fn status(&self) -> SignalStatus {
        self.status_within_at(self.stale_timeout_ns, monotonic_now_ns())
    }

    /// Current update sequence / generation (`0` if never updated, lock-free).
    #[inline]
    #[must_use]
    pub fn generation(&self) -> u64 {
        self.generation.load(Ordering::Acquire)
    }

    /// Latest sample hardware timestamp in nanoseconds (`0` if never updated, lock-free).
    #[inline]
    #[must_use]
    pub fn latest_timestamp_ns(&self) -> u64 {
        if self.generation.load(Ordering::Acquire) == 0 {
            return 0;
        }
        self.timestamp_ns.load(Ordering::Relaxed)
    }

    /// Latest sample local reception timestamp in nanoseconds (`None` if never updated, lock-free).
    #[inline]
    #[must_use]
    pub fn latest_received_ns(&self) -> Option<u64> {
        if self.generation.load(Ordering::Acquire) == 0 {
            return None;
        }
        Some(self.received_ns.load(Ordering::Relaxed))
    }

    /// Age since last sample arrived in seconds (`f64::INFINITY` if no sample yet, lock-free).
    #[must_use]
    pub fn age_seconds(&self) -> f64 {
        let Some(received_ns) = self.latest_received_ns() else {
            return f64::INFINITY;
        };
        let age_ns = monotonic_now_ns().saturating_sub(received_ns);
        age_ns as f64 * 1e-9
    }

    /// Age since last sample arrived in milliseconds (`f64::INFINITY` if no sample yet).
    #[must_use]
    pub fn latency_ms(&self) -> f64 {
        let age_s = self.age_seconds();
        if age_s.is_finite() {
            age_s * 1e3
        } else {
            f64::INFINITY
        }
    }

    /// Compute `(age_s, status)` from a sample's `received_ns` and `connected` without re-locking.
    #[inline]
    #[must_use]
    pub fn age_and_status(&self, received_ns: Option<u64>, connected: bool) -> (f64, SignalStatus) {
        let Some(rec) = received_ns else {
            let st = if connected {
                SignalStatus::NotAvailable
            } else {
                SignalStatus::Disconnected
            };
            return (f64::INFINITY, st);
        };
        let age_ns = monotonic_now_ns().saturating_sub(rec);
        let age_s = age_ns as f64 * 1e-9;
        let st = if !connected {
            SignalStatus::Disconnected
        } else if age_ns > self.stale_timeout_ns {
            SignalStatus::Stale
        } else {
            SignalStatus::Ok
        };
        (age_s, st)
    }
}

/// Type-erased refreshable handle for optional batched [`Signal::refresh_all`].
pub trait Refreshable {
    /// Refresh this signal's local snapshot and return its updated status.
    fn refresh_status(&self) -> SignalStatus;
    /// Refresh this signal's local snapshot and return its status using a pre-captured `now_ns`.
    fn refresh_status_at(&self, now_ns: u64) -> SignalStatus {
        let _ = now_ns;
        self.refresh_status()
    }
    /// True if the latest refresh observed a brand-new sample.
    fn has_updated(&self) -> bool;
    /// Current sample sequence number (`0` if never updated).
    fn sequence(&self) -> u64;
    /// Age since last update in seconds (`f64::INFINITY` if never updated).
    fn age_seconds(&self) -> f64;
}

#[derive(Debug)]
struct SignalCursor<T> {
    flags: AtomicU8,
    last_seen_gen: AtomicU64,
    cached_ts_ns: AtomicU64,
    cached_rec_ns: AtomicU64,
    snapshot: RwLock<Option<Sample<T>>>,
}

/// Phoenix 6-style timestamped signal handle.
///
/// Supports inline chainable per-signal `.refresh()` (never forcing `refresh_all`),
/// updated-since-last-read tracking (`has_updated()` / `sequence()`), age & freshness
/// inspection (`age_seconds()`, `is_fresh()`, `is_fresh_within()`, `is_stale()`), and
/// fail-loud checked reads (`require()`, `require_f64()`, etc.).
#[derive(Clone, Debug)]
pub struct Signal<T> {
    name: String,
    slot: Arc<SignalSlot<T>>,
    cursor: Arc<SignalCursor<T>>,
}

impl<T: Clone> Signal<T> {
    /// Construct a signal backed by `slot`.
    #[must_use]
    pub fn from_slot(name: impl Into<String>, slot: Arc<SignalSlot<T>>) -> Self {
        Self {
            name: name.into(),
            slot,
            cursor: Arc::new(SignalCursor {
                flags: AtomicU8::new(0),
                last_seen_gen: AtomicU64::new(0),
                cached_ts_ns: AtomicU64::new(0),
                cached_rec_ns: AtomicU64::new(0),
                snapshot: RwLock::new(None),
            }),
        }
    }

    /// Diagnostic signal name (e.g. `"raze-front/reef-loc/pose"`).
    #[inline]
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// Pull the latest sample into this signal's snapshot and update [`Self::has_updated`].
    ///
    /// Lock-free on unchanged idle ticks; reuses existing snapshot heap capacity (`clone_from`)
    /// when a new frame arrives.
    #[inline]
    pub fn refresh(&self) -> &Self {
        let slot_gen = self.slot.generation();
        let flags = self.cursor.flags.load(Ordering::Acquire);
        if (flags & FLAG_HAS_REFRESHED) != 0
            && self.cursor.last_seen_gen.load(Ordering::Relaxed) == slot_gen
        {
            if (flags & FLAG_UPDATED) != 0 {
                self.cursor
                    .flags
                    .fetch_and(!FLAG_UPDATED, Ordering::Release);
            }
            return self;
        }
        self.refresh_slow(slot_gen);
        self
    }

    #[cold]
    #[inline(never)]
    fn refresh_slow(&self, slot_gen: u64) {
        let Ok(mut snap) = self.cursor.snapshot.write() else {
            return;
        };
        let prev_flags = self.cursor.flags.load(Ordering::Relaxed);
        let prev_gen = self.cursor.last_seen_gen.load(Ordering::Relaxed);
        if (prev_flags & FLAG_HAS_REFRESHED) != 0 && prev_gen == slot_gen {
            self.cursor
                .flags
                .store(prev_flags & !FLAG_UPDATED, Ordering::Release);
            return;
        }

        let mut new_gen = 0_u64;
        let mut new_ts = 0_u64;
        let mut new_rec = 0_u64;
        let mut has_sample = false;

        self.slot.with_latest(|latest, _| {
            if let Some(src) = latest {
                new_gen = src.generation;
                new_ts = src.timestamp_ns;
                new_rec = src.received_ns;
                has_sample = true;
                if let Some(dst) = snap.as_mut() {
                    dst.value.clone_from(&src.value);
                    dst.timestamp_ns = src.timestamp_ns;
                    dst.received_ns = src.received_ns;
                    dst.generation = src.generation;
                } else {
                    *snap = Some(src.clone());
                }
            } else {
                *snap = None;
            }
        });

        let updated = new_gen > prev_gen;
        let mut next_flags = FLAG_HAS_REFRESHED;
        if updated {
            next_flags |= FLAG_UPDATED;
        }
        if has_sample {
            next_flags |= FLAG_HAS_SAMPLE;
        }
        self.cursor.cached_ts_ns.store(new_ts, Ordering::Relaxed);
        self.cursor.cached_rec_ns.store(new_rec, Ordering::Relaxed);
        self.cursor.last_seen_gen.store(new_gen, Ordering::Relaxed);
        self.cursor.flags.store(next_flags, Ordering::Release);
    }

    /// Borrow the active sample (refreshed snapshot or live latest) without cloning.
    #[inline]
    pub fn with_active<R>(&self, f: impl FnOnce(Option<&Sample<T>>) -> R) -> R {
        if (self.cursor.flags.load(Ordering::Acquire) & FLAG_HAS_REFRESHED) != 0 {
            if let Ok(snap) = self.cursor.snapshot.read() {
                return f(snap.as_ref());
            }
            return f(None);
        }
        self.slot.with_latest(|s, _| f(s))
    }

    #[inline]
    fn active_sample(&self) -> Option<Sample<T>> {
        if (self.cursor.flags.load(Ordering::Acquire) & FLAG_HAS_REFRESHED) != 0 {
            return self.cursor.snapshot.read().ok().and_then(|s| s.clone());
        }
        self.slot.latest()
    }

    /// True if a NEW sample arrived since the previous [`Self::refresh`] (or since creation
    /// if [`Self::refresh`] has not yet been called). Lock-free.
    #[inline]
    #[must_use]
    pub fn has_updated(&self) -> bool {
        let flags = self.cursor.flags.load(Ordering::Acquire);
        if (flags & FLAG_HAS_REFRESHED) != 0 {
            return (flags & FLAG_UPDATED) != 0;
        }
        self.slot.generation() > self.cursor.last_seen_gen.load(Ordering::Relaxed)
    }

    /// Monotonic sample sequence number (`0` if no sample has arrived). Lock-free.
    #[inline]
    #[must_use]
    pub fn sequence(&self) -> u64 {
        let flags = self.cursor.flags.load(Ordering::Acquire);
        if (flags & FLAG_HAS_REFRESHED) != 0 {
            return self.cursor.last_seen_gen.load(Ordering::Relaxed);
        }
        self.slot.generation()
    }

    /// Alias for [`Self::sequence`].
    #[inline]
    #[must_use]
    pub fn generation(&self) -> u64 {
        self.sequence()
    }

    /// True if at least one sample has arrived on this signal. Lock-free.
    #[inline]
    #[must_use]
    pub fn is_present(&self) -> bool {
        let flags = self.cursor.flags.load(Ordering::Acquire);
        if (flags & FLAG_HAS_REFRESHED) != 0 {
            return (flags & FLAG_HAS_SAMPLE) != 0;
        }
        self.slot.generation() > 0
    }

    #[inline]
    fn active_received_ns(&self) -> Option<u64> {
        let flags = self.cursor.flags.load(Ordering::Acquire);
        if (flags & FLAG_HAS_REFRESHED) != 0 {
            if (flags & FLAG_HAS_SAMPLE) != 0 {
                return Some(self.cursor.cached_rec_ns.load(Ordering::Relaxed));
            }
            return None;
        }
        self.slot.latest_received_ns()
    }

    /// Seconds elapsed since the active sample arrived (`f64::INFINITY` if not present). Lock-free.
    #[inline]
    #[must_use]
    pub fn age_seconds(&self) -> f64 {
        let Some(received_ns) = self.active_received_ns() else {
            return f64::INFINITY;
        };
        let age_ns = monotonic_now_ns().saturating_sub(received_ns);
        age_ns as f64 * 1e-9
    }

    /// Milliseconds elapsed since the active sample arrived (`f64::INFINITY` if not present).
    #[inline]
    #[must_use]
    pub fn age_ms(&self) -> f64 {
        let s = self.age_seconds();
        if s.is_finite() {
            s * 1e3
        } else {
            f64::INFINITY
        }
    }

    /// Alias for [`Self::age_ms`].
    #[inline]
    #[must_use]
    pub fn latency_ms(&self) -> f64 {
        self.age_ms()
    }

    /// Hardware / clock-synced sample timestamp in nanoseconds (`0` if not present). Lock-free.
    #[inline]
    #[must_use]
    pub fn timestamp_ns(&self) -> u64 {
        let flags = self.cursor.flags.load(Ordering::Acquire);
        if (flags & FLAG_HAS_REFRESHED) != 0 {
            if (flags & FLAG_HAS_SAMPLE) != 0 {
                return self.cursor.cached_ts_ns.load(Ordering::Relaxed);
            }
            return 0;
        }
        self.slot.latest_timestamp_ns()
    }

    /// Hardware / clock-synced sample timestamp in seconds (`timestamp_ns * 1e-9`).
    #[inline]
    #[must_use]
    pub fn timestamp_s(&self) -> f64 {
        self.timestamp_ns() as f64 * 1e-9
    }

    /// Current signal health status using a pre-captured `now_ns` (lock-free).
    #[inline]
    #[must_use]
    pub fn status_within_at(&self, max_age_ns: u64, now_ns: u64) -> SignalStatus {
        if !self.slot.is_connected() {
            return SignalStatus::Disconnected;
        }
        let Some(received_ns) = self.active_received_ns() else {
            return SignalStatus::NotAvailable;
        };
        let age_ns = now_ns.saturating_sub(received_ns);
        if age_ns > max_age_ns {
            SignalStatus::Stale
        } else {
            SignalStatus::Ok
        }
    }

    /// Current signal health status using the default staleness window (lock-free).
    #[inline]
    #[must_use]
    pub fn status(&self) -> SignalStatus {
        self.status_within_at(self.slot.stale_timeout_ns(), monotonic_now_ns())
    }

    /// Current signal health status using a caller-specified maximum age (lock-free).
    #[inline]
    #[must_use]
    pub fn status_within(&self, max_age: Duration) -> SignalStatus {
        let max_ns = u64::try_from(max_age.as_nanos()).unwrap_or(u64::MAX);
        self.status_within_at(max_ns, monotonic_now_ns())
    }

    /// True if present, connected, and within the default staleness timeout.
    #[inline]
    #[must_use]
    pub fn is_fresh(&self) -> bool {
        self.status() == SignalStatus::Ok
    }

    /// True if present, connected, and no older than `max_age`.
    #[inline]
    #[must_use]
    pub fn is_fresh_within(&self, max_age: Duration) -> bool {
        self.status_within(max_age) == SignalStatus::Ok
    }

    /// True if missing, disconnected, or older than `max_age`.
    #[inline]
    #[must_use]
    pub fn is_stale(&self, max_age: Duration) -> bool {
        !self.is_fresh_within(max_age)
    }

    /// Borrow the active value without cloning or checking staleness (`None` if missing).
    #[inline]
    pub fn with_get<R>(&self, f: impl FnOnce(&T) -> R) -> Option<R> {
        self.with_active(|sample| sample.map(|s| f(&s.value)))
    }

    /// Borrow the active value with fail-loud freshness/connection checks and zero clones.
    #[inline]
    pub fn with_require<R>(&self, f: impl FnOnce(&T) -> R) -> Result<R, SignalError> {
        self.with_require_within(self.slot.stale_timeout(), f)
    }

    /// Borrow the active value with an explicit `max_age` freshness window and zero clones.
    #[inline]
    pub fn with_require_within<R>(
        &self,
        max_age: Duration,
        f: impl FnOnce(&T) -> R,
    ) -> Result<R, SignalError> {
        if !self.slot.is_connected() {
            return Err(SignalError::Disconnected {
                signal: self.name.clone(),
            });
        }
        let max_ns = u64::try_from(max_age.as_nanos()).unwrap_or(u64::MAX);
        self.with_active(|sample| {
            let Some(sample) = sample else {
                return Err(SignalError::Missing {
                    signal: self.name.clone(),
                });
            };
            let age_ns = monotonic_now_ns().saturating_sub(sample.received_ns);
            if age_ns > max_ns {
                return Err(SignalError::Stale {
                    signal: self.name.clone(),
                    age_s: age_ns as f64 * 1e-9,
                    max_age_s: max_age.as_secs_f64(),
                });
            }
            Ok(f(&sample.value))
        })
    }

    /// Fail-loud checked read using the default staleness window.
    #[inline]
    pub fn require(&self) -> Result<T, SignalError> {
        self.require_within(self.slot.stale_timeout())
    }

    /// Fail-loud checked read using an explicit `max_age` freshness window.
    #[inline]
    pub fn require_within(&self, max_age: Duration) -> Result<T, SignalError> {
        self.with_require_within(max_age, Clone::clone)
    }

    /// Returns `Some(value)` if any sample has been received, or `None` if missing.
    #[inline]
    #[must_use]
    pub fn try_get(&self) -> Option<T> {
        self.active_sample().map(|s| s.value)
    }

    /// Returns the latest value, or `fallback` if missing.
    #[inline]
    #[must_use]
    pub fn get_or(&self, fallback: T) -> T {
        self.try_get().unwrap_or(fallback)
    }

    /// Returns the latest value, or `T::default()` if missing.
    #[inline]
    #[must_use]
    pub fn get(&self) -> T
    where
        T: Default,
    {
        self.try_get().unwrap_or_default()
    }

    /// Bounded sample history (oldest to newest).
    #[must_use]
    pub fn history(&self) -> Vec<Sample<T>> {
        self.slot.history()
    }
}

impl Signal<()> {
    /// Optional batched refresh of multiple heterogeneous signals at once (single clock read).
    pub fn refresh_all(signals: &[&dyn Refreshable]) -> Vec<SignalStatus> {
        let now = monotonic_now_ns();
        signals.iter().map(|s| s.refresh_status_at(now)).collect()
    }
}

impl<T: Clone> Refreshable for Signal<T> {
    fn refresh_status(&self) -> SignalStatus {
        self.refresh().status()
    }

    fn refresh_status_at(&self, now_ns: u64) -> SignalStatus {
        self.refresh()
            .status_within_at(self.slot.stale_timeout_ns(), now_ns)
    }

    fn has_updated(&self) -> bool {
        Signal::has_updated(self)
    }

    fn sequence(&self) -> u64 {
        Signal::sequence(self)
    }

    fn age_seconds(&self) -> f64 {
        Signal::age_seconds(self)
    }
}

/// Typed accessors (both optional and fail-loud `require_*`) on dynamic [`Signal<Value>`] ports.
impl Signal<Value> {
    #[inline]
    #[must_use]
    pub fn as_f64(&self) -> Option<f64> {
        self.with_active(|s| s.and_then(|x| x.value.as_f64()))
    }

    pub fn require_f64(&self) -> Result<f64, SignalError> {
        self.with_require(|val| {
            val.as_f64().ok_or_else(|| SignalError::TypeMismatch {
                signal: self.name.clone(),
                expected: "f64",
                actual: val.value_type(),
            })
        })?
    }

    #[inline]
    #[must_use]
    pub fn as_i64(&self) -> Option<i64> {
        self.with_active(|s| s.and_then(|x| x.value.as_i64()))
    }

    pub fn require_i64(&self) -> Result<i64, SignalError> {
        self.with_require(|val| {
            val.as_i64().ok_or_else(|| SignalError::TypeMismatch {
                signal: self.name.clone(),
                expected: "i64",
                actual: val.value_type(),
            })
        })?
    }

    #[inline]
    #[must_use]
    pub fn as_bool(&self) -> Option<bool> {
        self.with_active(|s| s.and_then(|x| x.value.as_bool()))
    }

    pub fn require_bool(&self) -> Result<bool, SignalError> {
        self.with_require(|val| {
            val.as_bool().ok_or_else(|| SignalError::TypeMismatch {
                signal: self.name.clone(),
                expected: "bool",
                actual: val.value_type(),
            })
        })?
    }

    #[must_use]
    pub fn as_string(&self) -> Option<String> {
        self.with_active(|s| s.and_then(|x| x.value.as_str().map(str::to_owned)))
    }

    pub fn require_string(&self) -> Result<String, SignalError> {
        self.with_require(|val| {
            val.as_str()
                .map(str::to_owned)
                .ok_or_else(|| SignalError::TypeMismatch {
                    signal: self.name.clone(),
                    expected: "string",
                    actual: val.value_type(),
                })
        })?
    }

    #[must_use]
    pub fn as_f64_vec(&self) -> Option<Vec<f64>> {
        self.with_active(|s| s.and_then(|x| x.value.as_f64_vec()))
    }

    pub fn require_f64_vec(&self) -> Result<Vec<f64>, SignalError> {
        self.with_require(|val| {
            val.as_f64_vec().ok_or_else(|| SignalError::TypeMismatch {
                signal: self.name.clone(),
                expected: "Vec<f64>",
                actual: val.value_type(),
            })
        })?
    }

    #[must_use]
    pub fn as_bytes(&self) -> Option<Vec<u8>> {
        self.with_active(|s| s.and_then(|x| x.value.as_bytes().map(<[u8]>::to_vec)))
    }

    pub fn require_bytes(&self) -> Result<Vec<u8>, SignalError> {
        self.with_require(|val| {
            val.as_bytes()
                .map(<[u8]>::to_vec)
                .ok_or_else(|| SignalError::TypeMismatch {
                    signal: self.name.clone(),
                    expected: "bytes",
                    actual: val.value_type(),
                })
        })?
    }

    #[must_use]
    pub fn as_json(&self) -> serde_json::Value {
        self.with_active(|s| s.map_or(serde_json::Value::Null, |x| x.value.as_json()))
    }
}
