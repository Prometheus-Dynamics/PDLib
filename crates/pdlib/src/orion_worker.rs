//! Dedicated background Orion worker thread per endpoint.
//!
//! Because `orion::Orion` uses `Rc<RefCell<...>>` internally (`!Send`), each pooled
//! endpoint owns a single dedicated OS thread that handles connection, automatic
//! reconnect with capped backoff, resource discovery, topic subscriptions, sample
//! decoding, and synchronous action execution.

use crate::decode::{
    decode_board_fast_json, decode_detections_json, decode_orion_field, decode_outputs_json,
};
use crate::error::{Error, Result};
use crate::runtime::Runtime;
use crate::target::selector_matches;
use crate::types::{Color, DeviceInfo, LedPattern, Transform3d};
use crate::value::Value;
use orion::actions::{ActionCall, Outcome, Target as ActionTarget};
use orion::topics::{Back, FieldType, Next, Subscriber};
use orion::types::ResourceName;
use orion::{Address, Identity, Options, Orion, Patience, Roles};
use orion_msg_topics::Declare;
use orion_wire::Decode;
use std::collections::{HashMap, HashSet};
use std::fmt::NumBuffer;
use std::mem::DropGuard;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Condvar, Mutex, mpsc};
use std::thread;
use std::time::{Duration, Instant};

/// Action request sent from user threads to the endpoint's Orion worker thread.
pub enum WorkerAction {
    ListPipelines {
        selector: Option<String>,
    },
    ActivatePipeline {
        selector: Option<String>,
        name: String,
    },
    SetParam {
        selector: Option<String>,
        pipeline: String,
        key: String,
        value: Value,
    },
    GetMount {
        selector: Option<String>,
    },
    SetMount {
        selector: Option<String>,
        mount: Transform3d,
    },
    SetLed {
        selector: Option<String>,
        pattern: LedPattern,
        brightness: f64,
    },
    QueryDetections {
        selector: Option<String>,
    },
    SetSensor {
        selector: Option<String>,
        field: String,
        value: Value,
    },
}

enum WorkerMsg {
    Action {
        action: WorkerAction,
        reply: mpsc::Sender<Result<serde_json::Value>>,
    },
    SubscribeLemnos(String),
}

/// Handle to one pooled endpoint's background Orion worker thread.
pub struct EndpointHandle {
    endpoint: String,
    tx: mpsc::Sender<WorkerMsg>,
    connected: Arc<AtomicBool>,
    conn_notify: Arc<(Mutex<bool>, Condvar)>,
}

impl EndpointHandle {
    /// Spawn a background worker thread for `endpoint`.
    #[must_use]
    pub fn spawn(endpoint: String, runtime: Arc<Runtime>) -> Arc<Self> {
        let (tx, rx) = mpsc::channel();
        let connected = Arc::new(AtomicBool::new(false));
        let conn_notify = Arc::new((Mutex::new(false), Condvar::new()));

        let ep_clone = endpoint.clone();
        let conn_clone = Arc::clone(&connected);
        let notify_clone = Arc::clone(&conn_notify);

        let _ = thread::Builder::new()
            .name(format!("pdlib-orion-{ep_clone}"))
            .spawn(move || {
                worker_loop(ep_clone, runtime, rx, conn_clone, notify_clone);
            });

        Arc::new(Self {
            endpoint,
            tx,
            connected,
            conn_notify,
        })
    }

    #[must_use]
    pub fn is_connected(&self) -> bool {
        self.connected.load(Ordering::Acquire)
    }

    pub fn wait_connected(&self, timeout: Duration) -> bool {
        if self.is_connected() {
            return true;
        }
        let (lock, cv) = &*self.conn_notify;
        let Ok(guard) = lock.lock() else {
            return self.is_connected();
        };
        if *guard {
            return true;
        }
        let Ok((guard, _)) = cv.wait_timeout_while(guard, timeout, |c| !*c) else {
            return self.is_connected();
        };
        *guard
    }

    pub fn request_lemnos_device(&self, device_name: &str) {
        let _ = self
            .tx
            .send(WorkerMsg::SubscribeLemnos(device_name.to_owned()));
    }

    pub fn execute(&self, action: WorkerAction, timeout: Duration) -> Result<serde_json::Value> {
        let (reply_tx, reply_rx) = mpsc::channel();
        self.tx
            .send(WorkerMsg::Action {
                action,
                reply: reply_tx,
            })
            .map_err(|_| Error::Disconnected(format!("worker stopped for {}", self.endpoint)))?;
        reply_rx
            .recv_timeout(timeout)
            .map_err(|_| Error::Timeout(format!("action timed out on {}", self.endpoint)))?
    }
}

struct ActiveSub {
    resource: String,
    kind: SubKind,
    sub: Subscriber,
    fields: Vec<(String, FieldType)>,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum SubKind {
    HeliosDetections,
    HeliosBoardFast,
    HeliosOutputs,
    LemnosValues,
}

fn worker_loop(
    endpoint: String,
    runtime: Arc<Runtime>,
    rx: mpsc::Receiver<WorkerMsg>,
    connected: Arc<AtomicBool>,
    conn_notify: Arc<(Mutex<bool>, Condvar)>,
) -> ! {
    let mut backoff = Duration::from_millis(200);
    let max_backoff = Duration::from_secs(5);
    let mut wanted_lemnos: HashSet<String> = HashSet::new();

    loop {
        // Drain pending messages while disconnected so requests fail fast instead of hanging.
        while let Ok(msg) = rx.try_recv() {
            match msg {
                WorkerMsg::SubscribeLemnos(dev) => {
                    wanted_lemnos.insert(dev);
                }
                WorkerMsg::Action { reply, .. } => {
                    let _ = reply.send(Err(Error::Disconnected(format!(
                        "endpoint {endpoint} is not connected"
                    ))));
                }
            }
        }

        let addr: Address = match endpoint.parse() {
            Ok(a) => a,
            Err(e) => {
                tracing::warn!("pdlib invalid address {endpoint}: {e}");
                thread::sleep(max_backoff);
                continue;
            }
        };

        let (client_name, key_path) = runtime
            .config
            .read()
            .map(|c| (c.client_name.clone(), c.operator_key_path.clone()))
            .unwrap_or_else(|_| ("pdlib".to_owned(), None));

        let identity = if matches!(addr, Address::Local(_)) {
            None
        } else {
            load_operator_identity(key_path.as_deref())
        };

        let options = Options {
            roles: Roles::CLIENT,
            identity,
            max_frame: 256 * 1024,
            timeout: Duration::from_secs(4),
            patience: Patience::Within(Duration::from_secs(2)),
            ..Options::default()
        };

        let orion = match Orion::connect_with(&addr, &client_name, options) {
            Ok(o) => o,
            Err(err) => {
                tracing::debug!("pdlib connect to {endpoint} failed: {err}");
                set_conn(&connected, &conn_notify, &runtime, &endpoint, false);
                thread::sleep(backoff);
                backoff = (backoff * 2).min(max_backoff);
                continue;
            }
        };

        backoff = Duration::from_millis(200);
        set_conn(&connected, &conn_notify, &runtime, &endpoint, true);
        // Unconditionally mark disconnected whenever this session loop exits (break or unwind).
        let _conn_guard = DropGuard::new((), |()| {
            set_conn(&connected, &conn_notify, &runtime, &endpoint, false);
        });

        let mut subs: HashMap<String, ActiveSub> = HashMap::new();
        let mut helios_resources: Vec<String> = Vec::new();
        let mut lemnos_resources: Vec<String> = Vec::new();
        let mut clock_offset_ns: i64 = orion.clock().map(|c| c.offset_ns).unwrap_or(0);
        let mut last_discover = Instant::now() - Duration::from_secs(10);
        let mut last_clock = Instant::now();

        loop {
            // Periodic resource discovery & subscription attachment
            if last_discover.elapsed() >= Duration::from_secs(2) {
                last_discover = Instant::now();
                match orion.resources("") {
                    Ok(found) => {
                        let mut infos = Vec::with_capacity(found.len());
                        helios_resources.clear();
                        lemnos_resources.clear();
                        for res in &found {
                            infos.push(DeviceInfo {
                                name: res.name.clone(),
                                kind: res.kind.clone(),
                                endpoint: endpoint.clone(),
                                topics: res.topics.clone(),
                                actions: res.actions.clone(),
                            });
                            if res.name.starts_with("helios-") {
                                helios_resources.push(res.name.clone());
                                attach_helios_topics(&orion, &res.name, &res.topics, &mut subs);
                            } else if res.name.starts_with("lemnos.") {
                                lemnos_resources.push(res.name.clone());
                            }
                        }
                        if let Ok(mut g) = runtime.discovered.write() {
                            g.insert(endpoint.clone(), infos);
                        }
                        attach_requested_lemnos(
                            &orion,
                            &lemnos_resources,
                            &wanted_lemnos,
                            &mut subs,
                        );
                    }
                    Err(e) if e.is_lost() => {
                        tracing::debug!("pdlib lost connection during discovery on {endpoint}");
                        break;
                    }
                    Err(e) => {
                        tracing::debug!("pdlib discovery error on {endpoint}: {e}");
                    }
                }
            }

            if last_clock.elapsed() >= Duration::from_secs(10) {
                last_clock = Instant::now();
                if let Ok(c) = orion.clock() {
                    clock_offset_ns = c.offset_ns;
                }
            }

            // Pump Orion session for incoming frames & heartbeats
            if let Err(e) = orion.pump(Duration::from_millis(5))
                && e.is_lost()
            {
                tracing::debug!("pdlib connection lost on {endpoint}: {e}");
                break;
            }

            // Drain all active topic subscriptions
            for active in subs.values_mut() {
                drain_subscription(active, &endpoint, clock_offset_ns, &runtime);
            }

            // Handle incoming commands from user threads
            while let Ok(msg) = rx.try_recv() {
                match msg {
                    WorkerMsg::SubscribeLemnos(dev) => {
                        wanted_lemnos.insert(dev);
                        attach_requested_lemnos(
                            &orion,
                            &lemnos_resources,
                            &wanted_lemnos,
                            &mut subs,
                        );
                    }
                    WorkerMsg::Action { action, reply } => {
                        let res =
                            handle_action(&orion, &helios_resources, &lemnos_resources, action);
                        let lost = matches!(&res, Err(Error::Disconnected(_)));
                        let _ = reply.send(res);
                        if lost {
                            break;
                        }
                    }
                }
            }
        }

        drop(_conn_guard);
        thread::sleep(backoff);
    }
}

fn set_conn(
    flag: &AtomicBool,
    notify: &(Mutex<bool>, Condvar),
    runtime: &Runtime,
    endpoint: &str,
    state: bool,
) {
    flag.store(state, Ordering::Release);
    if let Ok(mut g) = notify.0.lock() {
        *g = state;
        notify.1.notify_all();
    }
    runtime.set_endpoint_connected(endpoint, state);
}

fn attach_helios_topics(
    orion: &Orion,
    res_name: &str,
    topics: &[String],
    subs: &mut HashMap<String, ActiveSub>,
) {
    let mut candidates: Vec<(String, SubKind)> = Vec::new();
    for topic in topics {
        let kind = if topic.ends_with(".detections") {
            SubKind::HeliosDetections
        } else if topic.ends_with(".board_fast") {
            SubKind::HeliosBoardFast
        } else if topic.ends_with(".outputs")
            || topic.ends_with(".ports")
            || topic.contains(".pipeline.")
        {
            SubKind::HeliosOutputs
        } else {
            continue;
        };
        candidates.push((topic.clone(), kind));
    }

    // Proactively subscribe to `<resource>.outputs` for Linux HeliOS boards so custom Daedalus
    // host output ports stream immediately (even if declared after initial discovery).
    if !res_name.contains("esp32") {
        let outputs_topic = format!("{res_name}.outputs");
        if !candidates.iter().any(|(t, _)| t == &outputs_topic) {
            candidates.push((outputs_topic, SubKind::HeliosOutputs));
        }
    }

    for (topic, kind) in candidates {
        if subs.contains_key(&topic) {
            continue;
        }
        let back = Back {
            within: Duration::ZERO,
            count: 1,
            after: None,
        };
        let sub = orion
            .subscribe_back(&topic, &back)
            .or_else(|_| orion.subscribe(&topic));
        if let Ok(sub) = sub {
            subs.insert(
                topic,
                ActiveSub {
                    resource: res_name.to_owned(),
                    kind,
                    sub,
                    fields: Vec::new(),
                },
            );
        }
    }
}

fn attach_requested_lemnos(
    orion: &Orion,
    available: &[String],
    wanted: &HashSet<String>,
    subs: &mut HashMap<String, ActiveSub>,
) {
    for dev in available {
        let should_sub = wanted
            .iter()
            .any(|w| selector_matches(Some(w.as_str()), dev));
        if !should_sub {
            continue;
        }
        let topic = format!("{dev}.values");
        if subs.contains_key(&topic) {
            continue;
        }
        let back = Back {
            within: Duration::ZERO,
            count: 1,
            after: None,
        };
        let sub = orion
            .subscribe_back(&topic, &back)
            .or_else(|_| orion.subscribe(&topic));
        if let Ok(sub) = sub {
            subs.insert(
                topic,
                ActiveSub {
                    resource: dev.clone(),
                    kind: SubKind::LemnosValues,
                    sub,
                    fields: Vec::new(),
                },
            );
        }
    }
}

fn drain_subscription(
    active: &mut ActiveSub,
    endpoint: &str,
    clock_offset_ns: i64,
    runtime: &Runtime,
) {
    if active.kind == SubKind::LemnosValues && active.fields.is_empty() {
        active.fields = active.sub.with_declaration(|decl| {
            decl.and_then(|bytes| Declare::decode(bytes).ok())
                .map(|d| {
                    d.fields
                        .iter()
                        .flatten()
                        .map(|f| (f.name.to_owned(), f.ty))
                        .collect()
                })
                .unwrap_or_default()
        });
    }

    while let Next::Sample(sample) = active.sub.next() {
        let raw_ts = sample.time.as_nanos();
        let ts_ns = if clock_offset_ns >= 0 {
            raw_ts.saturating_sub(clock_offset_ns as u64)
        } else {
            raw_ts.saturating_add(clock_offset_ns.unsigned_abs())
        };
        let ts_ns = if ts_ns == 0 { raw_ts } else { ts_ns };

        match active.kind {
            SubKind::HeliosDetections => {
                if let Ok(text) = std::str::from_utf8(sample.payload)
                    && let Ok(json) = serde_json::from_str::<serde_json::Value>(text)
                {
                    let mount = runtime.mount_for(&active.resource);
                    let frame = decode_detections_json(&json, ts_ns, mount);
                    runtime.route_pipeline_frame(endpoint, &active.resource, &frame);
                }
            }
            SubKind::HeliosOutputs => {
                if let Ok(text) = std::str::from_utf8(sample.payload)
                    && let Ok(json) = serde_json::from_str::<serde_json::Value>(text)
                {
                    let mount = runtime.mount_for(&active.resource);
                    let frame = decode_outputs_json(&json, ts_ns, mount);
                    runtime.route_pipeline_frame(endpoint, &active.resource, &frame);
                }
            }
            SubKind::HeliosBoardFast => {
                if let Ok(text) = std::str::from_utf8(sample.payload)
                    && let Ok(json) = serde_json::from_str::<serde_json::Value>(text)
                {
                    let mount = runtime.mount_for(&active.resource);
                    let fast = decode_board_fast_json(&json, ts_ns, mount);
                    runtime.route_board_fast(endpoint, &active.resource, &fast);
                }
            }
            SubKind::LemnosValues => {
                let idx = usize::from(sample.field.0);
                if let Some((field_name, field_ty)) = active.fields.get(idx)
                    && let Some(val) = decode_orion_field(*field_ty, sample.payload)
                {
                    runtime.route_lemnos_field(endpoint, &active.resource, field_name, val, ts_ns);
                }
            }
        }
    }
}

fn handle_action(
    orion: &Orion,
    helios_resources: &[String],
    lemnos_resources: &[String],
    action: WorkerAction,
) -> Result<serde_json::Value> {
    match action {
        WorkerAction::ListPipelines { selector } => {
            let res = pick_resource(helios_resources, selector.as_deref())?;
            call_helios_json(orion, res, "board.pipeline.list", &serde_json::json!({}))
        }
        WorkerAction::ActivatePipeline { selector, name } => {
            let res = pick_resource(helios_resources, selector.as_deref())?;
            call_helios_json(
                orion,
                res,
                "board.pipeline.activate",
                &serde_json::json!({ "name": name }),
            )
        }
        WorkerAction::SetParam {
            selector,
            pipeline,
            key,
            value,
        } => {
            let res = pick_resource(helios_resources, selector.as_deref())?;
            let mut body = serde_json::Map::new();
            if !pipeline.is_empty() {
                body.insert("name".into(), serde_json::Value::String(pipeline));
            }
            body.insert(key, value.as_json());
            call_helios_json(
                orion,
                res,
                "board.pipeline.patch",
                &serde_json::Value::Object(body),
            )
        }
        WorkerAction::GetMount { selector } => {
            let res = pick_resource(helios_resources, selector.as_deref())?;
            call_helios_json(orion, res, "camera.mount.get", &serde_json::json!({}))
        }
        WorkerAction::SetMount { selector, mount } => {
            let res = pick_resource(helios_resources, selector.as_deref())?;
            let args = serde_json::json!({
                "transform": {
                    "translation": {
                        "x": mount.translation.x,
                        "y": mount.translation.y,
                        "z": mount.translation.z
                    },
                    "rotation": {
                        "w": mount.rotation.w,
                        "x": mount.rotation.x,
                        "y": mount.rotation.y,
                        "z": mount.rotation.z
                    }
                }
            });
            call_helios_json(orion, res, "camera.mount.set", &args)
        }
        WorkerAction::QueryDetections { selector } => {
            let res = pick_resource(helios_resources, selector.as_deref())?;
            call_helios_json(
                orion,
                res,
                "board.pipeline.detections",
                &serde_json::json!({}),
            )
        }
        WorkerAction::SetLed {
            selector,
            pattern,
            brightness,
        } => {
            let res = pick_resource(helios_resources, selector.as_deref())?;
            let b = brightness.clamp(0.0, 1.0);
            let color = match pattern {
                LedPattern::Off => Color::BLACK,
                LedPattern::Solid(c)
                | LedPattern::Breathe { color: c, .. }
                | LedPattern::Chase { color: c, .. }
                | LedPattern::Blink { color: c, .. } => c,
                LedPattern::Rainbow { .. } => Color::CYAN,
            };
            let r = (f64::from(color.r) * b).round() as u8;
            let g = (f64::from(color.g) * b).round() as u8;
            let bl = (f64::from(color.b) * b).round() as u8;

            if res.contains("esp32") {
                let args = if matches!(pattern, LedPattern::Off) {
                    serde_json::json!({ "action": "led.set", "r": 0, "g": 0, "b": 0 })
                } else {
                    serde_json::json!({ "action": "led.set", "r": r, "g": g, "b": bl })
                };
                call_helios_json(orion, res, "board.action", &args)
            } else {
                let pixels: Vec<[u8; 4]> = (0..16).map(|_| [r, g, bl, 0]).collect();
                call_helios_json(
                    orion,
                    res,
                    "board.ring.set",
                    &serde_json::json!({ "pixels": pixels }),
                )
            }
        }
        WorkerAction::SetSensor {
            selector,
            field,
            value,
        } => {
            let res = pick_resource(lemnos_resources, selector.as_deref())?;
            let target: ResourceName = res
                .parse()
                .map_err(|e| Error::InvalidArgument(format!("bad resource {res}: {e}")))?;
            let action_name = format!("{res}.set");
            let mut int_buf = NumBuffer::new();
            let owned_val;
            let val_str: &str = match &value {
                Value::Bool(true) => "true",
                Value::Bool(false) => "false",
                Value::Int(i) => i.format_into(&mut int_buf),
                Value::String(s) => s.as_str(),
                Value::Float(f) => {
                    owned_val = f.to_string();
                    &owned_val
                }
                other => {
                    owned_val = other.as_json().to_string();
                    &owned_val
                }
            };
            let arg_text = format!("{field} {val_str}");
            let mut run = orion
                .run(&ActionCall {
                    name: &action_name,
                    target: ActionTarget::Resource(target),
                    args: arg_text.as_bytes(),
                    deadline_ms: 5_000,
                    detached: false,
                })
                .map_err(|e| {
                    if e.is_lost() {
                        Error::Disconnected(e.to_string())
                    } else {
                        Error::Orion(e.to_string())
                    }
                })?;
            let finished = run.finish(Duration::from_secs(5)).map_err(|e| {
                if e.is_lost() {
                    Error::Disconnected(e.to_string())
                } else {
                    Error::Orion(e.to_string())
                }
            })?;
            if finished.outcome != Outcome::Succeeded {
                return Err(Error::Orion(format!(
                    "{action_name} failed ({:?}): {}",
                    finished.outcome, finished.detail
                )));
            }
            let text = String::from_utf8_lossy(&finished.output).into_owned();
            Ok(serde_json::Value::String(text))
        }
    }
}

fn pick_resource<'a>(resources: &'a [String], selector: Option<&str>) -> Result<&'a str> {
    if let Some(found) = resources
        .iter()
        .find(|r| selector_matches(selector, r.as_str()))
    {
        return Ok(found.as_str());
    }
    Err(Error::NotFound(format!(
        "no matching resource for selector {:?} (known: {:?})",
        selector, resources
    )))
}

fn call_helios_json(
    orion: &Orion,
    resource: &str,
    action_name: &str,
    args: &serde_json::Value,
) -> Result<serde_json::Value> {
    let target: ResourceName = resource
        .parse()
        .map_err(|e| Error::InvalidArgument(format!("invalid resource {resource}: {e}")))?;
    let bytes = serde_json::to_vec(args).map_err(|e| Error::Internal(e.to_string()))?;
    let mut run = orion
        .run(&ActionCall {
            name: action_name,
            target: ActionTarget::Resource(target),
            args: &bytes,
            deadline_ms: 5_000,
            detached: false,
        })
        .map_err(|e| {
            if e.is_lost() {
                Error::Disconnected(e.to_string())
            } else {
                Error::Orion(e.to_string())
            }
        })?;
    let finished = run.finish(Duration::from_secs(5)).map_err(|e| {
        if e.is_lost() {
            Error::Disconnected(e.to_string())
        } else {
            Error::Orion(e.to_string())
        }
    })?;
    if finished.outcome != Outcome::Succeeded {
        return Err(Error::Orion(format!(
            "{action_name} on {resource} failed ({:?}): {}",
            finished.outcome, finished.detail
        )));
    }
    if finished.output.is_empty() {
        return Ok(serde_json::Value::Null);
    }
    serde_json::from_slice(&finished.output).or_else(|_| {
        Ok(serde_json::Value::String(
            String::from_utf8_lossy(&finished.output).into_owned(),
        ))
    })
}

/// Auto-load the 32-byte raw or 64-hex-char Orion operator identity key.
fn load_operator_identity(explicit: Option<&Path>) -> Option<Identity> {
    let mut candidates: Vec<PathBuf> = Vec::new();
    if let Some(p) = explicit {
        candidates.push(p.to_path_buf());
    }
    if let Ok(env_key) = std::env::var("PDLIB_KEY")
        && !env_key.trim().is_empty()
    {
        candidates.push(PathBuf::from(env_key.trim()));
    }
    if let Ok(home) = std::env::var("HOME") {
        let home = PathBuf::from(home);
        candidates.push(home.join(".local/share/atlas/orion-operator.key"));
        candidates.push(home.join(".config/atlas/identity.key"));
    }

    for path in candidates {
        if let Ok(raw) = std::fs::read(&path) {
            if raw.len() == 32 {
                let mut key = [0_u8; 32];
                key.copy_from_slice(&raw);
                return Some(Identity::from_secret(&key));
            }
            if let Ok(text) = std::str::from_utf8(&raw) {
                let hex = text.trim();
                if hex.len() == 64 && hex.is_ascii() {
                    let mut key = [0_u8; 32];
                    let mut ok = true;
                    for (dst, pair) in key.iter_mut().zip(hex.as_bytes().chunks(2)) {
                        match std::str::from_utf8(pair)
                            .ok()
                            .and_then(|s| u8::from_str_radix(s, 16).ok())
                        {
                            Some(b) => *dst = b,
                            None => {
                                ok = false;
                                break;
                            }
                        }
                    }
                    if ok {
                        return Some(Identity::from_secret(&key));
                    }
                }
            }
        }
    }
    None
}
