//! Phoenix 6-style timestamped `Signal<T>` with per-signal chainable `.refresh()`,
//! rich freshness / age / updated-since-last-read tracking, fail-loud `require*()` reads,
//! bounded history, and optional batched `Signal::refresh_all`.

use crate::types::ValueType;
use crate::value::Value;
use std::collections::VecDeque;
use std::sync::{Arc, OnceLock, RwLock};
use std::time::{Duration, Instant};
use thiserror::Error;

/// Default history capacity retained per signal.
pub const DEFAULT_HISTORY: usize = 32;

/// Default staleness threshold before a signal reports [`SignalStatus::Stale`].
pub const DEFAULT_STALE_TIMEOUT: Duration = Duration::from_millis(250);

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
#[must_use]
pub fn monotonic_now_ns() -> u64 {
    static START: OnceLock<Instant> = OnceLock::new();
    let start = START.get_or_init(Instant::now);
    u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX)
}

#[derive(Debug)]
struct SlotInner<T> {
    latest: Option<Sample<T>>,
    history: VecDeque<Sample<T>>,
    max_history: usize,
    connected: bool,
    generation: u64,
}

/// Shared backing store for a [`Signal<T>`], updated by the Orion worker thread or simulator.
#[derive(Debug)]
pub struct SignalSlot<T> {
    inner: RwLock<SlotInner<T>>,
    stale_timeout: Duration,
}

impl<T: Clone> SignalSlot<T> {
    /// Create a new empty signal slot.
    #[must_use]
    pub fn new(max_history: usize, stale_timeout: Duration) -> Self {
        Self {
            inner: RwLock::new(SlotInner {
                latest: None,
                history: VecDeque::with_capacity(max_history.min(64)),
                max_history: max_history.max(1),
                connected: true,
                generation: 0,
            }),
            stale_timeout,
        }
    }

    /// Push a new sample into this slot.
    pub fn publish(&self, value: T, timestamp_ns: u64) {
        let received_ns = monotonic_now_ns();
        let ts = if timestamp_ns == 0 {
            received_ns
        } else {
            timestamp_ns
        };
        if let Ok(mut guard) = self.inner.write() {
            guard.generation = guard.generation.saturating_add(1);
            let sample = Sample {
                value,
                timestamp_ns: ts,
                received_ns,
                generation: guard.generation,
            };
            guard.latest = Some(sample.clone());
            guard.connected = true;
            if guard.history.len() >= guard.max_history {
                guard.history.pop_front();
            }
            guard.history.push_back(sample);
        }
    }

    /// Mark the backing connection status.
    pub fn set_connected(&self, connected: bool) {
        if let Ok(mut guard) = self.inner.write() {
            guard.connected = connected;
        }
    }

    /// True if the backing connection is up.
    #[must_use]
    pub fn is_connected(&self) -> bool {
        self.inner.read().map(|g| g.connected).unwrap_or(false)
    }

    /// Default staleness threshold configured for this slot.
    #[must_use]
    pub const fn stale_timeout(&self) -> Duration {
        self.stale_timeout
    }

    /// Read the latest sample snapshot.
    #[must_use]
    pub fn latest(&self) -> Option<Sample<T>> {
        self.inner.read().ok().and_then(|g| g.latest.clone())
    }

    /// Read bounded sample history (oldest to newest).
    #[must_use]
    pub fn history(&self) -> Vec<Sample<T>> {
        self.inner
            .read()
            .map(|g| g.history.iter().cloned().collect())
            .unwrap_or_default()
    }

    /// Compute current [`SignalStatus`] using `max_age`.
    #[must_use]
    pub fn status_within(&self, max_age: Duration) -> SignalStatus {
        let Ok(guard) = self.inner.read() else {
            return SignalStatus::NotAvailable;
        };
        if !guard.connected {
            return SignalStatus::Disconnected;
        }
        let Some(ref latest) = guard.latest else {
            return SignalStatus::NotAvailable;
        };
        let age_ns = monotonic_now_ns().saturating_sub(latest.received_ns);
        let max_ns = u64::try_from(max_age.as_nanos()).unwrap_or(u64::MAX);
        if age_ns > max_ns {
            SignalStatus::Stale
        } else {
            SignalStatus::Ok
        }
    }

    /// Compute current [`SignalStatus`] with the default staleness threshold.
    #[must_use]
    pub fn status(&self) -> SignalStatus {
        self.status_within(self.stale_timeout)
    }

    /// Current update sequence / generation (`0` if never updated).
    #[must_use]
    pub fn generation(&self) -> u64 {
        self.inner.read().map(|g| g.generation).unwrap_or(0)
    }

    /// Age since last sample arrived in seconds (`f64::INFINITY` if no sample yet).
    #[must_use]
    pub fn age_seconds(&self) -> f64 {
        let Some(latest) = self.latest() else {
            return f64::INFINITY;
        };
        let age_ns = monotonic_now_ns().saturating_sub(latest.received_ns);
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
}

/// Type-erased refreshable handle for optional batched [`Signal::refresh_all`].
pub trait Refreshable {
    /// Refresh this signal's local snapshot and return its updated status.
    fn refresh_status(&self) -> SignalStatus;
    /// True if the latest refresh observed a brand-new sample.
    fn has_updated(&self) -> bool;
    /// Current sample sequence number (`0` if never updated).
    fn sequence(&self) -> u64;
    /// Age since last update in seconds (`f64::INFINITY` if never updated).
    fn age_seconds(&self) -> f64;
}

#[derive(Debug)]
struct SignalCursor<T> {
    snapshot: Option<Sample<T>>,
    last_seen_gen: u64,
    updated: bool,
    has_refreshed: bool,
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
    cursor: Arc<RwLock<SignalCursor<T>>>,
}

impl<T: Clone> Signal<T> {
    /// Construct a signal backed by `slot`.
    #[must_use]
    pub fn from_slot(name: impl Into<String>, slot: Arc<SignalSlot<T>>) -> Self {
        Self {
            name: name.into(),
            slot,
            cursor: Arc::new(RwLock::new(SignalCursor {
                snapshot: None,
                last_seen_gen: 0,
                updated: false,
                has_refreshed: false,
            })),
        }
    }

    /// Diagnostic signal name (e.g. `"raze-front/reef-loc/pose"`).
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// Pull the latest sample into this signal's snapshot and update [`Self::has_updated`].
    ///
    /// Returns `&self` for ergonomic inline chaining:
    /// ```no_run
    /// # use pdlib::Pipeline;
    /// let pipe = Pipeline::new("raze-front", "algae-detector");
    /// let cx = pipe.output("centroid_x");
    /// if let Ok(x) = cx.refresh().require_f64() {
    ///     println!("centroid_x = {x}");
    /// }
    /// ```
    pub fn refresh(&self) -> &Self {
        let latest = self.slot.latest();
        let new_gen = latest.as_ref().map_or(0, |s| s.generation);
        if let Ok(mut cur) = self.cursor.write() {
            cur.updated = new_gen > cur.last_seen_gen;
            cur.last_seen_gen = new_gen;
            cur.snapshot = latest;
            cur.has_refreshed = true;
        }
        self
    }

    fn active_sample(&self) -> Option<Sample<T>> {
        if let Ok(cur) = self.cursor.read()
            && cur.has_refreshed
        {
            return cur.snapshot.clone();
        }
        self.slot.latest()
    }

    /// True if a NEW sample arrived since the previous [`Self::refresh`] (or since creation
    /// if [`Self::refresh`] has not yet been called).
    #[must_use]
    pub fn has_updated(&self) -> bool {
        if let Ok(cur) = self.cursor.read() {
            if cur.has_refreshed {
                return cur.updated;
            }
            return self.slot.generation() > cur.last_seen_gen;
        }
        false
    }

    /// Monotonic sample sequence number (`0` if no sample has arrived).
    #[must_use]
    pub fn sequence(&self) -> u64 {
        self.active_sample().map_or(0, |s| s.generation)
    }

    /// Alias for [`Self::sequence`].
    #[must_use]
    pub fn generation(&self) -> u64 {
        self.sequence()
    }

    /// True if at least one sample has arrived on this signal.
    #[must_use]
    pub fn is_present(&self) -> bool {
        self.active_sample().is_some()
    }

    /// Seconds elapsed since the active sample arrived (`f64::INFINITY` if not present).
    #[must_use]
    pub fn age_seconds(&self) -> f64 {
        let Some(sample) = self.active_sample() else {
            return f64::INFINITY;
        };
        let age_ns = monotonic_now_ns().saturating_sub(sample.received_ns);
        age_ns as f64 * 1e-9
    }

    /// Milliseconds elapsed since the active sample arrived (`f64::INFINITY` if not present).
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
    #[must_use]
    pub fn latency_ms(&self) -> f64 {
        self.age_ms()
    }

    /// Hardware / clock-synced sample timestamp in nanoseconds (`0` if not present).
    #[must_use]
    pub fn timestamp_ns(&self) -> u64 {
        self.active_sample().map_or(0, |s| s.timestamp_ns)
    }

    /// Hardware / clock-synced sample timestamp in seconds (`timestamp_ns * 1e-9`).
    #[must_use]
    pub fn timestamp_s(&self) -> f64 {
        self.timestamp_ns() as f64 * 1e-9
    }

    /// Current signal health status using the default staleness window.
    #[must_use]
    pub fn status(&self) -> SignalStatus {
        self.status_within(self.slot.stale_timeout())
    }

    /// Current signal health status using a caller-specified maximum age.
    #[must_use]
    pub fn status_within(&self, max_age: Duration) -> SignalStatus {
        if !self.slot.is_connected() {
            return SignalStatus::Disconnected;
        }
        let Some(sample) = self.active_sample() else {
            return SignalStatus::NotAvailable;
        };
        let age_ns = monotonic_now_ns().saturating_sub(sample.received_ns);
        let max_ns = u64::try_from(max_age.as_nanos()).unwrap_or(u64::MAX);
        if age_ns > max_ns {
            SignalStatus::Stale
        } else {
            SignalStatus::Ok
        }
    }

    /// True if present, connected, and within the default staleness timeout.
    #[must_use]
    pub fn is_fresh(&self) -> bool {
        self.status() == SignalStatus::Ok
    }

    /// True if present, connected, and no older than `max_age`.
    #[must_use]
    pub fn is_fresh_within(&self, max_age: Duration) -> bool {
        self.status_within(max_age) == SignalStatus::Ok
    }

    /// True if missing, disconnected, or older than `max_age`.
    #[must_use]
    pub fn is_stale(&self, max_age: Duration) -> bool {
        !self.is_fresh_within(max_age)
    }

    /// Fail-loud checked read using the default staleness window.
    pub fn require(&self) -> Result<T, SignalError> {
        self.require_within(self.slot.stale_timeout())
    }

    /// Fail-loud checked read using an explicit `max_age` freshness window.
    pub fn require_within(&self, max_age: Duration) -> Result<T, SignalError> {
        if !self.slot.is_connected() {
            return Err(SignalError::Disconnected {
                signal: self.name.clone(),
            });
        }
        let Some(sample) = self.active_sample() else {
            return Err(SignalError::Missing {
                signal: self.name.clone(),
            });
        };
        let age_s = monotonic_now_ns().saturating_sub(sample.received_ns) as f64 * 1e-9;
        let max_age_s = max_age.as_secs_f64();
        if age_s > max_age_s {
            return Err(SignalError::Stale {
                signal: self.name.clone(),
                age_s,
                max_age_s,
            });
        }
        Ok(sample.value)
    }

    /// Returns `Some(value)` if any sample has been received, or `None` if missing.
    #[must_use]
    pub fn try_get(&self) -> Option<T> {
        self.active_sample().map(|s| s.value)
    }

    /// Returns the latest value, or `fallback` if missing.
    #[must_use]
    pub fn get_or(&self, fallback: T) -> T {
        self.try_get().unwrap_or(fallback)
    }

    /// Returns the latest value, or `T::default()` if missing.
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
    /// Optional batched refresh of multiple heterogeneous signals at once.
    pub fn refresh_all(signals: &[&dyn Refreshable]) -> Vec<SignalStatus> {
        signals.iter().map(|s| s.refresh_status()).collect()
    }
}

impl<T: Clone> Refreshable for Signal<T> {
    fn refresh_status(&self) -> SignalStatus {
        self.refresh().status()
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
    #[must_use]
    pub fn as_f64(&self) -> Option<f64> {
        self.try_get().and_then(|v| v.as_f64())
    }

    pub fn require_f64(&self) -> Result<f64, SignalError> {
        let val = self.require()?;
        val.as_f64().ok_or_else(|| SignalError::TypeMismatch {
            signal: self.name.clone(),
            expected: "f64",
            actual: val.value_type(),
        })
    }

    #[must_use]
    pub fn as_i64(&self) -> Option<i64> {
        self.try_get().and_then(|v| v.as_i64())
    }

    pub fn require_i64(&self) -> Result<i64, SignalError> {
        let val = self.require()?;
        val.as_i64().ok_or_else(|| SignalError::TypeMismatch {
            signal: self.name.clone(),
            expected: "i64",
            actual: val.value_type(),
        })
    }

    #[must_use]
    pub fn as_bool(&self) -> Option<bool> {
        self.try_get().and_then(|v| v.as_bool())
    }

    pub fn require_bool(&self) -> Result<bool, SignalError> {
        let val = self.require()?;
        val.as_bool().ok_or_else(|| SignalError::TypeMismatch {
            signal: self.name.clone(),
            expected: "bool",
            actual: val.value_type(),
        })
    }

    #[must_use]
    pub fn as_string(&self) -> Option<String> {
        self.try_get().and_then(|v| v.as_str().map(str::to_owned))
    }

    pub fn require_string(&self) -> Result<String, SignalError> {
        let val = self.require()?;
        val.as_str()
            .map(str::to_owned)
            .ok_or_else(|| SignalError::TypeMismatch {
                signal: self.name.clone(),
                expected: "string",
                actual: val.value_type(),
            })
    }

    #[must_use]
    pub fn as_f64_vec(&self) -> Option<Vec<f64>> {
        self.try_get().and_then(|v| v.as_f64_vec())
    }

    pub fn require_f64_vec(&self) -> Result<Vec<f64>, SignalError> {
        let val = self.require()?;
        val.as_f64_vec().ok_or_else(|| SignalError::TypeMismatch {
            signal: self.name.clone(),
            expected: "Vec<f64>",
            actual: val.value_type(),
        })
    }

    #[must_use]
    pub fn as_bytes(&self) -> Option<Vec<u8>> {
        self.try_get()
            .and_then(|v| v.as_bytes().map(<[u8]>::to_vec))
    }

    pub fn require_bytes(&self) -> Result<Vec<u8>, SignalError> {
        let val = self.require()?;
        val.as_bytes()
            .map(<[u8]>::to_vec)
            .ok_or_else(|| SignalError::TypeMismatch {
                signal: self.name.clone(),
                expected: "bytes",
                actual: val.value_type(),
            })
    }

    #[must_use]
    pub fn as_json(&self) -> serde_json::Value {
        self.try_get()
            .map_or(serde_json::Value::Null, |v| v.as_json())
    }
}
