//! `labctl hub`: the Mac stands in for the controller board (host-link mode).
//!
//! The TX and RX ESP32-S3 boards connect over USB. Structure:
//!
//! * **router** (one thread, owns all link state): assigns each serial port
//!   to TX/RX from its Hello, runs `lab_core::ctrl::Controller` for liveness
//!   and discovery, sends what it is asked to, and fans every peer frame out
//!   to subscribers and the dashboard event stream;
//! * **orchestrator** (per request, blocking): runs sync measurements —
//!   prepare radios → run → collect → analyze — for each [`SyncMethod`];
//! * **HTTP** (tokio/axum): dashboard, JSON API, server-sent events.

use std::collections::BTreeMap;
use std::convert::Infallible;
use std::net::SocketAddr;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::{mpsc, Arc, RwLock};
use std::thread;
use std::time::{Duration, Instant};

use anyhow::{bail, Context, Result};
use axum::extract::State;
use axum::http::StatusCode;
use axum::response::sse::{Event as SseEvent, KeepAlive, Sse};
use axum::response::{Html, IntoResponse, Response};
use axum::routing::{get, post};
use axum::{Json, Router};
use lab_core::ctrl::Controller;
use lab_core::{Action, Port};
use lab_proto::{Board, Cmd, CmdBody, Hello, Msg, Status, SyncMethod};
use serde::{Deserialize, Serialize};
use tokio::sync::broadcast;
use tokio_stream::wrappers::BroadcastStream;
use tokio_stream::StreamExt;

use crate::serial::{self, Conn, ConnWriter, Event};
use crate::sync::{self, PairReport};

const DASHBOARD: &str = include_str!("dashboard.html");
const TICK: Duration = Duration::from_millis(50);
/// M1 acceptance: wired TX↔RX residual jitter.
pub const WIRED_MAX_JITTER_US: f64 = 50.0;

// ===================== shared state =====================

#[derive(Debug, Clone, Serialize)]
pub struct BoardView {
    pub board: Board,
    pub port: Option<String>,
    pub ready: bool,
    pub hello: Option<Hello>,
    pub status: Option<Status>,
    pub last_seen_ms_ago: Option<u64>,
}

/// One method's outcome. `variant` distinguishes analyses of the same run
/// (e.g. ESP-NOW frames timed in the callback vs. by the radio).
#[derive(Debug, Clone, Serialize)]
pub struct MethodResult {
    pub method: SyncMethod,
    pub variant: String,
    pub ok: bool,
    pub message: String,
    pub requested: u16,
    pub matched: usize,
    pub pair: Option<PairReport>,
    /// Rough expectation for context, e.g. "1–5 µs".
    pub expected: &'static str,
    /// Only the wired method has a pass/fail criterion.
    pub pass: Option<bool>,
}

#[derive(Debug, Clone, Serialize)]
pub struct SyncReport {
    pub events: u16,
    pub period_ms: u16,
    pub results: Vec<MethodResult>,
}

#[derive(Debug, Clone, Default, Serialize)]
pub struct Snapshot {
    pub boards: Vec<BoardView>,
    pub unknown_ports: Vec<String>,
    pub sync_running: bool,
    pub sync_progress: Option<String>,
    pub last_sync: Option<SyncReport>,
    pub warnings: Vec<String>,
}

/// A decoded frame from a peer, as seen by subscribers.
#[derive(Debug, Clone)]
pub struct PeerFrame {
    pub src: Board,
    pub msg: Msg,
}

// Host-side only; size is irrelevant (see serial::Event).
#[allow(clippy::large_enum_variant)]
enum In {
    Ev(usize, Event),
    Closed(usize),
    Send(Port, Msg),
    Subscribe(mpsc::Sender<PeerFrame>),
}

// ===================== router =====================

struct ConnState {
    path: String,
    writer: ConnWriter,
    port: Option<Port>,
    open: bool,
}

struct LinkRouter {
    ctrl: Controller,
    conns: Vec<ConnState>,
    subs: Vec<mpsc::Sender<PeerFrame>>,
    t0: Instant,
    snap: Arc<RwLock<Snapshot>>,
    events: broadcast::Sender<String>,
}

fn port_of(board: Board) -> Option<Port> {
    match board {
        Board::Tx => Some(Port::Tx),
        Board::Rx => Some(Port::Rx),
        _ => None,
    }
}

impl LinkRouter {
    fn now_ms(&self) -> u64 {
        self.t0.elapsed().as_millis() as u64
    }

    fn emit(&self, v: serde_json::Value) {
        let _ = self.events.send(v.to_string());
    }

    /// Send to the conn assigned to `port`; while none is, try every
    /// unidentified conn (that is how discovery reaches new boards).
    fn send_to(&mut self, port: Port, msg: &Msg) {
        let assigned = self.conns.iter().any(|c| c.open && c.port == Some(port));
        for c in self.conns.iter_mut().filter(|c| c.open) {
            if c.port == Some(port) || (!assigned && c.port.is_none()) {
                if let Err(e) = c.writer.send(msg) {
                    eprintln!("hub: write to {} failed: {e:#}", c.path);
                }
            }
        }
    }

    fn run_actions(&mut self, actions: lab_core::Actions) {
        for a in actions {
            match a {
                Action::Send(Port::Host, _) | Action::SendHello(_) | Action::SendStatus(_) => {
                    // Addressed to the host: that is us.
                }
                Action::Send(p, m) => self.send_to(p, &m),
                // The controller never asks for these in hub mode: sync runs
                // are driven by the orchestrator, straight to the peers.
                Action::Pulse { .. } | Action::RadioPrepare { .. } | Action::RadioRun { .. } => {}
            }
        }
    }

    fn on_event(&mut self, i: usize, ev: Event) {
        let now = self.now_ms();
        let path = self.conns[i].path.clone();
        match ev {
            Event::Text(t) => {
                if !t.is_empty() {
                    self.emit(serde_json::json!({"t": now, "port": path, "text": t}));
                }
            }
            Event::Frame { hdr, msg } => {
                let src = Board::from_src(hdr.src).unwrap_or(Board::Unknown);
                let m = match msg {
                    Ok(m) => m,
                    Err(e) => {
                        self.emit(serde_json::json!({"t": now, "port": path, "src": src, "seq": hdr.seq, "error": e.to_string()}));
                        return;
                    }
                };
                if let Msg::Hello(h) = &m {
                    if let Some(p) = port_of(h.board) {
                        if self.conns[i].port != Some(p) {
                            self.conns[i].port = Some(p);
                            eprintln!("hub: {} is {}", path, h.board.name());
                        }
                    }
                }
                if let Some(p) = self.conns[i].port {
                    self.ctrl.on_peer(p, hdr.src, &m, now);
                }
                // High-rate sync events are summarised by the orchestrator;
                // keep them off the live log.
                if !matches!(m, Msg::SyncEvt(_) | Msg::TriggerEvt(_)) {
                    self.emit(serde_json::json!({"t": now, "port": path, "src": src, "seq": hdr.seq, "msg": m}));
                }
                let frame = PeerFrame { src, msg: m };
                self.subs.retain(|s| s.send(frame.clone()).is_ok());
            }
        }
    }

    fn publish(&self) {
        let now = self.now_ms();
        let mut boards = Vec::new();
        for b in [Board::Tx, Board::Rx] {
            let port = port_of(b).expect("peer board");
            let st = self.ctrl.peer(port).expect("peer port");
            boards.push(BoardView {
                board: b,
                port: self
                    .conns
                    .iter()
                    .find(|c| c.open && c.port == Some(port))
                    .map(|c| c.path.clone()),
                ready: st.ready(now),
                hello: st.hello.clone(),
                status: st.status,
                last_seen_ms_ago: st.last_seen_ms.map(|t| now.saturating_sub(t)),
            });
        }
        let mut warnings = Vec::new();
        for p in [Port::Tx, Port::Rx] {
            let n = self
                .conns
                .iter()
                .filter(|c| c.open && c.port == Some(p))
                .count();
            if n > 1 {
                warnings.push(format!(
                    "{n} ports claim to be {p:?}; flash one board as the other role"
                ));
            }
        }
        for c in self.conns.iter().filter(|c| !c.open) {
            warnings.push(format!(
                "{} disconnected (restart the hub after replugging)",
                c.path
            ));
        }
        let mut s = self.snap.write().unwrap();
        s.boards = boards;
        s.unknown_ports = self
            .conns
            .iter()
            .filter(|c| c.open && c.port.is_none())
            .map(|c| c.path.clone())
            .collect();
        s.warnings = warnings;
    }

    fn run(mut self, rx: mpsc::Receiver<In>) {
        let mut last_tick = Instant::now() - TICK;
        loop {
            match rx.recv_timeout(TICK) {
                Ok(In::Ev(i, ev)) => self.on_event(i, ev),
                Ok(In::Closed(i)) => {
                    self.conns[i].open = false;
                    eprintln!("hub: {} closed", self.conns[i].path);
                }
                Ok(In::Send(p, m)) => self.send_to(p, &m),
                Ok(In::Subscribe(s)) => self.subs.push(s),
                Err(mpsc::RecvTimeoutError::Timeout) => {}
                Err(mpsc::RecvTimeoutError::Disconnected) => return,
            }
            if last_tick.elapsed() >= TICK {
                last_tick = Instant::now();
                let a = self.ctrl.tick(self.now_ms());
                self.run_actions(a);
                self.publish();
            }
        }
    }
}

// ===================== orchestrator =====================

struct HubHandle {
    tx: mpsc::Sender<In>,
    snap: Arc<RwLock<Snapshot>>,
    events: broadcast::Sender<String>,
    busy: AtomicBool,
    next_id: AtomicU32,
}

impl HubHandle {
    fn cmd(&self, port: Port, body: CmdBody) -> u32 {
        // High bit marks hub-originated ids, apart from the controller's own.
        let cmd_id = self.next_id.fetch_add(1, Ordering::Relaxed) | 0x8000_0000;
        let _ = self.tx.send(In::Send(port, Msg::Cmd(Cmd { cmd_id, body })));
        cmd_id
    }

    fn progress(&self, text: Option<String>) {
        if let Some(t) = &text {
            eprintln!("hub: sync: {t}");
            let _ = self
                .events
                .send(serde_json::json!({ "sync_progress": t }).to_string());
        }
        self.snap.write().unwrap().sync_progress = text;
    }
}

fn method_name(m: SyncMethod) -> &'static str {
    match m {
        SyncMethod::Wired => "Wired trigger",
        SyncMethod::WifiTsf => "Wi-Fi TSF",
        SyncMethod::WifiFrame => "Wi-Fi sync frames",
        SyncMethod::Ble => "BLE advertising",
    }
}

fn expected(m: SyncMethod, radio_ts: bool) -> &'static str {
    match m {
        SyncMethod::Wired => "1–5 µs",
        SyncMethod::WifiTsf => "few–20 µs",
        SyncMethod::WifiFrame if radio_ts => "10–100 µs",
        SyncMethod::WifiFrame => "20–200 µs",
        SyncMethod::Ble => "100s µs – ms",
    }
}

/// Wait for the Ack to `cmd_id` from `from`.
fn wait_ack(
    rx: &mpsc::Receiver<PeerFrame>,
    from: Board,
    cmd_id: u32,
    timeout: Duration,
) -> Result<()> {
    let deadline = Instant::now() + timeout;
    loop {
        let Some(left) = deadline.checked_duration_since(Instant::now()) else {
            bail!(
                "no reply from {} within {} s",
                from.name(),
                timeout.as_secs()
            );
        };
        match rx.recv_timeout(left) {
            Ok(PeerFrame {
                src,
                msg: Msg::Ack(a),
            }) if src == from && a.cmd_id == cmd_id => {
                return if a.ok { Ok(()) } else { bail!("{}", a.error) };
            }
            Ok(_) => {}
            Err(_) => bail!(
                "no reply from {} within {} s",
                from.name(),
                timeout.as_secs()
            ),
        }
    }
}

fn failed(m: SyncMethod, requested: u16, message: String) -> MethodResult {
    MethodResult {
        method: m,
        variant: method_name(m).to_string(),
        ok: false,
        message,
        requested,
        matched: 0,
        pair: None,
        expected: expected(m, false),
        pass: (m == SyncMethod::Wired).then_some(false),
    }
}

fn run_method(h: &HubHandle, m: SyncMethod, events: u16, period_ms: u16) -> Vec<MethodResult> {
    let (stx, srx) = mpsc::channel();
    let _ = h.tx.send(In::Subscribe(stx));
    let name = method_name(m);

    // 1. Prepare radios: TX first (RX joins TX's access point).
    if m != SyncMethod::Wired {
        for b in [Board::Tx, Board::Rx] {
            h.progress(Some(format!("{name}: preparing {} radio…", b.name())));
            let id = h.cmd(port_of(b).unwrap(), CmdBody::SyncPrepare { method: m });
            if let Err(e) = wait_ack(&srx, b, id, Duration::from_secs(25)) {
                return vec![failed(m, events, format!("{} radio: {e:#}", b.name()))];
            }
        }
    }

    // 2. Run: RX first so it is already listening when TX starts sending.
    h.progress(Some(format!("{name}: running {events} × {period_ms} ms…")));
    while srx.try_recv().is_ok() {}
    let order: &[Board] = if m == SyncMethod::Wired {
        &[Board::Tx]
    } else {
        &[Board::Rx, Board::Tx]
    };
    for b in order {
        let body = if m == SyncMethod::Wired {
            CmdBody::SyncTest {
                pulses: events,
                period_ms,
            }
        } else {
            CmdBody::SyncRun {
                method: m,
                events,
                period_ms,
            }
        };
        let id = h.cmd(port_of(*b).unwrap(), body);
        if let Err(e) = wait_ack(&srx, *b, id, Duration::from_secs(3)) {
            return vec![failed(
                m,
                events,
                format!("{} rejected the run: {e:#}", b.name()),
            )];
        }
    }

    // 3. Collect. Wired edges arrive in order; wireless events carry k.
    let mut keyed: BTreeMap<Board, BTreeMap<u32, u64>> = BTreeMap::new();
    let mut phy: BTreeMap<u32, u64> = BTreeMap::new();
    let mut wired_n: BTreeMap<Board, u32> = BTreeMap::new();
    let extra: u64 = if m == SyncMethod::WifiTsf { 3 } else { 0 };
    let deadline =
        Instant::now() + Duration::from_millis((events as u64 + extra) * period_ms as u64 + 2500);
    let want = events as usize + extra as usize;
    while let Some(left) = deadline.checked_duration_since(Instant::now()) {
        let Ok(PeerFrame { src, msg }) = srx.recv_timeout(left) else {
            break;
        };
        if !matches!(src, Board::Tx | Board::Rx) {
            continue;
        }
        match msg {
            Msg::TriggerEvt(t) if m == SyncMethod::Wired => {
                let n = wired_n.entry(src).or_default();
                keyed.entry(src).or_default().insert(*n, t.t0_local_us);
                *n += 1;
            }
            Msg::SyncEvt(e) if e.method == m => {
                keyed.entry(src).or_default().insert(e.k, e.t_us);
                if let (Board::Rx, Some(p)) = (src, e.phy_us) {
                    phy.insert(e.k, p as u64);
                }
            }
            _ => {}
        }
        // Wired/TSF: both boards report every event; stop as soon as done.
        if matches!(m, SyncMethod::Wired | SyncMethod::WifiTsf)
            && [Board::Tx, Board::Rx]
                .iter()
                .all(|b| keyed.get(b).is_some_and(|v| v.len() >= want))
        {
            break;
        }
    }

    // 4. Analyze.
    let empty = BTreeMap::new();
    let ktx = keyed.get(&Board::Tx).unwrap_or(&empty);
    let krx = keyed.get(&Board::Rx).unwrap_or(&empty);
    let mut variants = vec![(name.to_string(), false, krx.clone())];
    if m == SyncMethod::WifiFrame && !phy.is_empty() {
        variants[0].0 = format!("{name} (callback time)");
        variants.push((format!("{name} (radio timestamp)"), true, phy));
    }
    variants
        .into_iter()
        .map(|(variant, radio_ts, rx_series)| {
            let pair = sync::analyze_keyed(Board::Tx, ktx, Board::Rx, &rx_series);
            let matched = pair.as_ref().map_or(0, |p| p.edges);
            let (ok, pass, message) = match &pair {
                None if m == SyncMethod::Wired => (
                    false,
                    Some(false),
                    format!(
                        "no edges (TX {}, RX {}): check jumpers TX GPIO5 → TX GPIO4 and RX GPIO4, and shared GND",
                        ktx.len(),
                        krx.len()
                    ),
                ),
                None => (
                    false,
                    None,
                    format!(
                        "too few matched events (TX {}, RX {})",
                        ktx.len(),
                        rx_series.len()
                    ),
                ),
                Some(p) if m == SyncMethod::Wired => {
                    let pass = p.jitter_us <= WIRED_MAX_JITTER_US;
                    (
                        true,
                        Some(pass),
                        format!(
                            "{}: residual jitter {:.1} µs {} {WIRED_MAX_JITTER_US} µs",
                            if pass { "PASS" } else { "FAIL" },
                            p.jitter_us,
                            if pass { "≤" } else { ">" }
                        ),
                    )
                }
                Some(p) => (
                    true,
                    None,
                    format!(
                        "max {:.1} µs, rms {:.1} µs over {} events",
                        p.jitter_us, p.rms_us, p.edges
                    ),
                ),
            };
            MethodResult {
                method: m,
                variant,
                ok,
                message,
                requested: events,
                matched,
                pair,
                expected: expected(m, radio_ts),
                pass,
            }
        })
        .collect()
}

fn run_sync(h: &HubHandle, methods: &[SyncMethod], events: u16, period_ms: u16) -> SyncReport {
    let mut results = Vec::new();
    for &m in methods {
        results.extend(run_method(h, m, events, period_ms));
        // Publish partial results so the dashboard fills in as it goes.
        let partial = SyncReport {
            events,
            period_ms,
            results: results.clone(),
        };
        h.snap.write().unwrap().last_sync = Some(partial.clone());
        let _ = h
            .events
            .send(serde_json::json!({ "sync": partial }).to_string());
    }
    h.progress(None);
    SyncReport {
        events,
        period_ms,
        results,
    }
}

// ===================== HTTP =====================

#[derive(Clone)]
struct AppState {
    hub: Arc<HubHandle>,
}

#[derive(Deserialize)]
struct SyncReq {
    /// "all", "wired", "wifi_tsf", "wifi_frame" or "ble".
    #[serde(default = "default_method")]
    method: String,
    #[serde(default = "default_events")]
    events: u16,
    #[serde(default = "default_period")]
    period_ms: u16,
}
fn default_method() -> String {
    "all".into()
}
fn default_events() -> u16 {
    20
}
fn default_period() -> u16 {
    100
}

const ALL: [SyncMethod; 4] = [
    SyncMethod::Wired,
    SyncMethod::WifiTsf,
    SyncMethod::WifiFrame,
    SyncMethod::Ble,
];

fn parse_methods(s: &str) -> Option<Vec<SyncMethod>> {
    Some(match s {
        "all" => ALL.to_vec(),
        "wired" => vec![SyncMethod::Wired],
        "wifi_tsf" => vec![SyncMethod::WifiTsf],
        "wifi_frame" => vec![SyncMethod::WifiFrame],
        "ble" => vec![SyncMethod::Ble],
        _ => return None,
    })
}

async fn api_status(State(st): State<AppState>) -> Json<Snapshot> {
    let mut s = st.hub.snap.read().unwrap().clone();
    s.sync_running = st.hub.busy.load(Ordering::Relaxed);
    Json(s)
}

async fn api_events(
    State(st): State<AppState>,
) -> Sse<impl tokio_stream::Stream<Item = Result<SseEvent, Infallible>>> {
    let stream = BroadcastStream::new(st.hub.events.subscribe())
        .filter_map(|r| r.ok())
        .map(|s| Ok(SseEvent::default().data(s)));
    Sse::new(stream).keep_alive(KeepAlive::default())
}

async fn api_sync(State(st): State<AppState>, Json(req): Json<SyncReq>) -> Response {
    let Some(methods) = parse_methods(&req.method) else {
        return (StatusCode::BAD_REQUEST, "unknown method").into_response();
    };
    if let Err(e) = lab_core::ctrl::validate_sync(req.events, req.period_ms) {
        return (StatusCode::BAD_REQUEST, e).into_response();
    }
    if st.hub.busy.swap(true, Ordering::AcqRel) {
        return (StatusCode::CONFLICT, "a sync run is already in progress").into_response();
    }
    let hub = Arc::clone(&st.hub);
    let r = tokio::task::spawn_blocking(move || {
        let r = run_sync(&hub, &methods, req.events, req.period_ms);
        hub.busy.store(false, Ordering::Release);
        r
    })
    .await;
    match r {
        Ok(report) => Json(report).into_response(),
        Err(e) => (StatusCode::INTERNAL_SERVER_ERROR, e.to_string()).into_response(),
    }
}

pub fn run(ports: Vec<String>, listen: SocketAddr) -> Result<()> {
    let ports = if ports.is_empty() {
        serial::lab_ports()?
    } else {
        ports
    };
    if ports.is_empty() {
        bail!("no ESP32 USB ports found (Espressif native USB or CH34x/CP210x/FTDI bridge). Plug in TX/RX or pass --port.");
    }

    let (hub_tx, hub_rx) = mpsc::channel::<In>();
    let mut conns = Vec::new();
    for (i, path) in ports.into_iter().enumerate() {
        let conn = Conn::open_path(path.clone()).with_context(|| format!("opening {path}"))?;
        let (path, writer, events) = conn.split();
        let tx = hub_tx.clone();
        thread::spawn(move || {
            for ev in events {
                if tx.send(In::Ev(i, ev)).is_err() {
                    return;
                }
            }
            let _ = tx.send(In::Closed(i));
        });
        eprintln!("hub: opened {path}");
        conns.push(ConnState {
            path,
            writer,
            port: None,
            open: true,
        });
    }

    let snap = Arc::new(RwLock::new(Snapshot::default()));
    let (events, _) = broadcast::channel::<String>(1024);
    let router = LinkRouter {
        ctrl: Controller::new(),
        conns,
        subs: Vec::new(),
        t0: Instant::now(),
        snap: Arc::clone(&snap),
        events: events.clone(),
    };
    thread::Builder::new()
        .name("hub".into())
        .spawn(move || router.run(hub_rx))?;

    let state = AppState {
        hub: Arc::new(HubHandle {
            tx: hub_tx,
            snap,
            events,
            busy: AtomicBool::new(false),
            next_id: AtomicU32::new(1),
        }),
    };
    let app = Router::new()
        .route("/", get(|| async { Html(DASHBOARD) }))
        .route("/api/status", get(api_status))
        .route("/api/events", get(api_events))
        .route("/api/sync", post(api_sync))
        .with_state(state);

    let rt = tokio::runtime::Builder::new_multi_thread()
        .enable_all()
        .build()?;
    rt.block_on(async move {
        let listener = tokio::net::TcpListener::bind(listen)
            .await
            .with_context(|| format!("binding {listen}"))?;
        eprintln!("hub: dashboard at http://{listen}/");
        axum::serve(listener, app).await?;
        Ok(())
    })
}
