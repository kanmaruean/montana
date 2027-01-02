//! `montana preview`: a local browser window to look over a graph's model and edit its inputs
//! before finalizing it.
//!
//! A small server on the loopback interface serves the page (HTML, CSS and a WebGL viewer, all
//! compiled into the binary, nothing fetched from the internet) and a JSON API that evaluates the
//! graph as the user edits it, saves it back to its file, and exports the geometry.
//!
//! The middle of the window shows the 3D model, the node graph, or both: the graph editor adds,
//! wires, renames and removes nodes, and keeps where each node sits in the graph file (`pos`).
//!
//! The window also has terminals (shells on this machine, for AI command-line tools) and shows
//! graphs an AI sends through Montana's MCP server as they arrive. Because a terminal runs any
//! command, every API call needs the random access token printed with the window's address: a
//! page on another site, or another user of this machine, cannot use the server without it.

pub mod http;
pub mod link;
pub mod live;
mod pull;
mod runs;
pub mod scene;
pub mod terminal;

use std::collections::{BTreeMap, BTreeSet};
use std::fs::{self, File, OpenOptions};
use std::hash::{DefaultHasher, Hasher};
use std::io::{self, Write};
use std::net::{Ipv4Addr, SocketAddr, TcpListener, TcpStream};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex, PoisonError};
use std::time::{Duration, Instant, UNIX_EPOCH};

use algo_core::{DataTree, Value};
use algo_graph::stop::{Run, Step, Wanted};
use algo_graph::{
    Endpoint, EvalCache, EvalOutput, GraphDoc, GraphError, InspectionReport, NodeRegistry, OutputSummary,
};
use base64::Engine as _;
use base64::engine::general_purpose::STANDARD as BASE64;
use serde::{Deserialize, Serialize};
use serde_json::{Value as JsonValue, json};

use self::http::{Request, Response};
use self::link::{SessionFile, SessionInfo, TOKEN_HEADER};
use self::live::{Live, Working};
use self::runs::Runs;
use self::scene::{Detail, SceneBuilder, SceneCache, encode_binary};
use self::terminal::{Spawn, Terminals};
use crate::export_io::{ExportKind, StepRequirement, after_download, export_eval_output_bytes};
use crate::saved_groups::{self, Kept};
use crate::text_inputs;

const INDEX_HTML: &str = include_str!("ui/index.html");
const APP_JS: &str = include_str!("ui/app.js");
const GRAPH_JS: &str = include_str!("ui/graph.js");
const GROUPS_JS: &str = include_str!("ui/groups.js");
const PULL_JS: &str = include_str!("ui/pull.js");
const READ_JS: &str = include_str!("ui/read.js");
const STYLE_CSS: &str = include_str!("ui/style.css");
const TERMINAL_HTML: &str = include_str!("ui/terminal.html");
const TERMINAL_JS: &str = include_str!("ui/terminal.js");
// xterm.js and its fit add-on (MIT), vendored unchanged apart from their source-map comment; see
// ui/vendor/README.md.
const XTERM_JS: &str = include_str!("ui/vendor/xterm.js");
const XTERM_CSS: &str = include_str!("ui/vendor/xterm.css");
const XTERM_FIT_JS: &str = include_str!("ui/vendor/addon-fit.js");

/// The port tried first when none is given; the next few are tried if it is taken.
pub const DEFAULT_PORT: u16 = 7878;
const PORTS_TO_TRY: u16 = 20;
/// Most connections answered at once; more are closed straight away.
const MAX_CONNECTIONS: usize = 64;
/// Most node outputs a client may ask to preview on top of the declared outputs.
const MAX_PREVIEW_ENDPOINTS: usize = 256;
/// Longest a long poll (terminal output, live updates) waits before answering with nothing.
const LONG_POLL: Duration = Duration::from_secs(25);
/// Most triangles of an output whose mesh is checked before the model is shown, when the page can
/// ask for the check later. This many take some 20 ms.
const CHECK_AT_ONCE: usize = 10_000;
/// While a slider is dragged, lattices and pipes that take longer than this are made rough.
const DRAG_NODE_TIME: Duration = Duration::from_millis(50);
/// Most bytes of keystrokes or pasted text taken in one request.
const MAX_INPUT_BYTES: usize = 1024 * 1024;

/// Everything the request handlers share.
pub struct PreviewState {
    pub graph_path: PathBuf,
    /// `(endpoint, text)` files loaded with `--text` or `--file`, or opened in the window,
    /// injected into every evaluation.
    pub texts: Mutex<Vec<(String, String)>>,
    pub registry: NodeRegistry,
    pub port: u16,
    /// The access token every API call must carry (see [`TOKEN_HEADER`]).
    pub token: String,
    /// The terminals, or `None` when the preview was started with `--no-terminal`.
    pub terminals: Option<Terminals>,
    /// Graphs sent in from outside (MCP) and the graph the window shows.
    pub live: Live,
    /// The folder of groups saved for other graphs, if there is one to use.
    pub groups_dir: Option<PathBuf>,
    /// Set by [`Self::stop`]: [`serve`] returns at the next connection.
    stopped: AtomicBool,
    /// Held from a save's stamp check to its rename, so overlapping saves run one at a time.
    save_lock: Mutex<()>,
    /// Node results of the last run, so the next run only re-runs nodes whose inputs changed.
    eval_cache: Mutex<EvalCache>,
    /// Layers built in the last run, so unchanged ones are not tessellated again.
    scene_cache: Mutex<SceneCache>,
    /// Outputs summaries of the last run by endpoint and node signature, for the same reason.
    summaries: Mutex<BTreeMap<(String, u64), OutputSummary>>,
    /// [`DRAG_NODE_TIME`], but for tests.
    drag_node_time: Duration,
    /// Something after a rough mesh failed in this drag, so the rest of it runs in full.
    rough_fails: AtomicBool,
    /// The page's runs under way, for `/api/stop`.
    runs: Runs,
}

impl PreviewState {
    pub fn new(graph_path: PathBuf, texts: Vec<(String, String)>, registry: NodeRegistry, port: u16) -> Self {
        Self {
            graph_path,
            texts: Mutex::new(texts),
            registry,
            port,
            token: new_token(),
            terminals: Some(Terminals::default()),
            live: Live::default(),
            groups_dir: saved_groups::default_dir(),
            stopped: AtomicBool::new(false),
            save_lock: Mutex::new(()),
            eval_cache: Mutex::new(EvalCache::default()),
            scene_cache: Mutex::new(SceneCache::default()),
            summaries: Mutex::new(BTreeMap::new()),
            drag_node_time: DRAG_NODE_TIME,
            rough_fails: AtomicBool::new(false),
            runs: Runs::default(),
        }
    }

    /// Evaluate with the kept node results. Two runs at once each get a share: the second starts
    /// from an empty cache (it is only slower), and the last to finish is kept.
    /// A draft makes lattices and pipes that take long rough, as solids are in its layers.
    fn evaluate(&self, doc: &GraphDoc, detail: Detail, run: &Run) -> (Result<EvalOutput, GraphError>, EvalCache) {
        let mut cache = std::mem::take(&mut *self.eval_cache.lock().unwrap_or_else(PoisonError::into_inner));
        let result = self.evaluate_at(doc, detail, &mut cache, run);
        (result, cache)
    }

    fn evaluate_at(
        &self,
        doc: &GraphDoc,
        detail: Detail,
        cache: &mut EvalCache,
        run: &Run,
    ) -> Result<EvalOutput, GraphError> {
        let failed = match detail {
            Detail::Full => {
                self.rough_fails.store(false, Ordering::SeqCst);
                false
            }
            Detail::Draft if self.rough_fails.load(Ordering::SeqCst) => false,
            Detail::Draft => match run.evaluate(doc, &self.registry, cache, Some(self.drag_node_time)) {
                Ok(out) => return Ok(out),
                // The graph may be at fault, or only the rough mesh.
                Err(GraphError::Eval { .. }) => true,
                Err(err) => return Err(err),
            },
        };
        let result = run.evaluate(doc, &self.registry, cache, None);
        if failed && result.is_ok() {
            self.rough_fails.store(true, Ordering::SeqCst);
        }
        result
    }

    /// [`Self::evaluate`] for one frame of a drag that pulls points of `node`: a few iterations on
    /// from its last shape (see [`pull`]), or the graph as sent where that can't run. The flag
    /// tells whether the shape has settled.
    fn evaluate_frame(
        &self,
        doc: &GraphDoc,
        node: &str,
        run: &Run,
    ) -> (Result<EvalOutput, GraphError>, EvalCache, bool) {
        let mut cache = std::mem::take(&mut *self.eval_cache.lock().unwrap_or_else(PoisonError::into_inner));
        if let Some(frame) = pull::frame(doc, node, &cache) {
            match self.evaluate_at(&frame, Detail::Draft, &mut cache, run) {
                Ok(out) => {
                    let settled = pull::converged(&out, node);
                    return (Ok(out), cache, settled);
                }
                Err(GraphError::Stopped) => return (Err(GraphError::Stopped), cache, false),
                Err(_) => {}
            }
        }
        let result = self.evaluate_at(doc, Detail::Draft, &mut cache, run);
        (result, cache, true)
    }

    fn keep_eval_cache(&self, cache: EvalCache) {
        *self.eval_cache.lock().unwrap_or_else(PoisonError::into_inner) = cache;
    }

    /// Turn the terminals off.
    pub fn without_terminals(mut self) -> Self {
        self.terminals = None;
        self
    }

    pub fn url(&self) -> String {
        format!("http://127.0.0.1:{}/", self.port)
    }

    /// End the terminals' programs and the page's runs, and let [`serve`] return, which frees the
    /// port.
    pub fn stop(&self) {
        self.stopped.store(true, Ordering::SeqCst);
        self.runs.end_all();
        if let Some(terminals) = &self.terminals {
            terminals.close_all();
        }
        // `serve` sits waiting for a connection: this one wakes it.
        let _ = TcpStream::connect_timeout(&SocketAddr::from((Ipv4Addr::LOCALHOST, self.port)), Duration::from_secs(1));
    }
}

/// 32 random bytes from the operating system, as hex.
fn new_token() -> String {
    let mut bytes = [0u8; 32];
    getrandom::fill(&mut bytes).expect("the operating system gives random bytes");
    bytes.iter().map(|b| format!("{b:02x}")).collect()
}

/// Compare without stopping at the first difference, so timing tells nothing about the token.
fn same_token(given: &str, token: &str) -> bool {
    given.len() == token.len() && given.bytes().zip(token.bytes()).fold(0u8, |acc, (a, b)| acc | (a ^ b)) == 0
}

/// Options of the `preview` command.
pub struct PreviewOptions {
    pub graph: PathBuf,
    pub text: Vec<String>,
    pub file: Vec<String>,
    pub port: Option<u16>,
    pub open_browser: bool,
    /// Offer terminals in the window.
    pub terminal: bool,
}

/// Bind the server, print its address, open the browser and serve until the process stops.
pub fn run(options: PreviewOptions, registry: NodeRegistry) -> Result<(), String> {
    if options.graph == Path::new("-") {
        return Err("preview needs a graph file to read and save, not stdin".into());
    }
    check_graph_file(&options.graph)?;
    let texts = text_inputs::load_specs(&options.text, &options.file)?;

    let preview = Preview::start(&options.graph, texts, options.port, options.terminal, registry)?;
    let url = preview.address();
    println!("Montana preview of '{}' at {url}", options.graph.display());
    println!("Edits are saved to the graph file only when you press Save. Press Ctrl+C to stop.");
    if preview.state.terminals.is_some() {
        println!(
            "The window has terminals that run commands on this machine as you; keep the address above to yourself (--no-terminal turns them off)."
        );
    }
    if let Some(note) = &preview.note {
        println!("Note: {note}");
    }
    if options.open_browser {
        open_browser(&url);
    }
    preview.wait();
    Ok(())
}

/// Read a graph file once before serving it, so a wrong path or a broken file fails here and not
/// in the window.
pub fn check_graph_file(path: &Path) -> Result<(), String> {
    let raw = fs::read_to_string(path).map_err(|e| format!("failed to read '{}': {e}", path.display()))?;
    serde_json::from_str::<GraphDoc>(&raw).map_err(|e| format!("failed to parse graph JSON: {e}"))?;
    Ok(())
}

/// A preview server running on its own thread, for `montana preview` and for each window of the
/// desktop app. Dropping it ends its terminals, frees the port and removes the session file.
pub struct Preview {
    pub state: Arc<PreviewState>,
    /// Something the user should know about, though the preview works.
    pub note: Option<String>,
    /// Lets Montana's MCP server, started by an AI tool anywhere on this machine, find this window
    /// and show the graphs it works on. Removed when the preview stops normally; a file left by a
    /// preview that was killed is removed by the next MCP server that finds nothing there.
    _session: Option<SessionFile>,
    server: Option<std::thread::JoinHandle<()>>,
}

impl Preview {
    /// Serve the graph at `path`, which [`check_graph_file`] should have passed.
    pub fn start(
        path: &Path,
        texts: Vec<(String, String)>,
        port: Option<u16>,
        terminals: bool,
        registry: NodeRegistry,
    ) -> Result<Self, String> {
        let listener = bind(port)?;
        let port = listener.local_addr().map_err(|e| e.to_string())?.port();
        let mut state = PreviewState::new(path.to_path_buf(), texts, registry, port);
        if !terminals {
            state = state.without_terminals();
        }
        let state = Arc::new(state);
        let mut note = None;
        let session = link::sessions_dir().and_then(|dir| {
            let info = SessionInfo {
                url: state.url(),
                token: state.token.clone(),
                graph_path: fs::canonicalize(path).unwrap_or_else(|_| path.to_path_buf()).display().to_string(),
                pid: std::process::id(),
            };
            SessionFile::write(&dir, &info, port)
                .map_err(|e| {
                    note = Some(format!(
                        "could not write the session file in '{}' ({e}); only programs started in this window's terminals can reach it over MCP.",
                        dir.display()
                    ));
                })
                .ok()
        });
        let served = Arc::clone(&state);
        let server = std::thread::spawn(move || serve(listener, served));
        Ok(Self { state, note, _session: session, server: Some(server) })
    }

    /// The address to open, with the access token: the page keeps the token and drops it from the
    /// address bar.
    pub fn address(&self) -> String {
        format!("{}?token={}", self.state.url(), self.state.token)
    }

    /// Serve until the process stops.
    pub fn wait(mut self) {
        if let Some(server) = self.server.take() {
            let _ = server.join();
        }
    }
}

impl Drop for Preview {
    fn drop(&mut self) {
        self.state.stop();
    }
}

fn bind(port: Option<u16>) -> Result<TcpListener, String> {
    if let Some(port) = port {
        return TcpListener::bind((Ipv4Addr::LOCALHOST, port))
            .map_err(|e| format!("cannot listen on 127.0.0.1:{port}: {e}"));
    }
    for port in DEFAULT_PORT..DEFAULT_PORT + PORTS_TO_TRY {
        if let Ok(listener) = TcpListener::bind((Ipv4Addr::LOCALHOST, port)) {
            return Ok(listener);
        }
    }
    TcpListener::bind((Ipv4Addr::LOCALHOST, 0)).map_err(|e| format!("cannot listen on 127.0.0.1: {e}"))
}

/// Accept connections until [`PreviewState::stop`], answering each on its own thread, at most
/// [`MAX_CONNECTIONS`] at a time.
pub fn serve(listener: TcpListener, state: Arc<PreviewState>) {
    let open = Arc::new(AtomicUsize::new(0));
    for stream in listener.incoming() {
        if state.stopped.load(Ordering::SeqCst) {
            return;
        }
        let Ok(stream) = stream else { continue };
        if open.fetch_add(1, Ordering::SeqCst) >= MAX_CONNECTIONS {
            open.fetch_sub(1, Ordering::SeqCst);
            drop(stream);
            continue;
        }
        let state = Arc::clone(&state);
        let slot = ConnectionSlot(Arc::clone(&open));
        std::thread::spawn(move || {
            let _slot = slot;
            let port = state.port;
            http::serve_connection(stream, port, |req| guard(&state, req), |req| handle(&state, req));
        });
    }
}

/// One of the [`MAX_CONNECTIONS`] slots, given back when its thread ends, even by a panic:
/// otherwise every panicking request would use one up for good, until the server refused all.
struct ConnectionSlot(Arc<AtomicUsize>);

impl Drop for ConnectionSlot {
    fn drop(&mut self) {
        self.0.fetch_sub(1, Ordering::SeqCst);
    }
}

/// Checks made from a request's head, before its body is read.
fn guard(state: &PreviewState, req: &Request) -> Result<(), Response> {
    check_token(state, req)?;
    if req.method == "POST" { check_post(state, req) } else { Ok(()) }
}

/// Every API call carries the access token. The page itself and its scripts hold no secrets and
/// are served without one.
fn check_token(state: &PreviewState, req: &Request) -> Result<(), Response> {
    if !req.path.starts_with("/api/") {
        return Ok(());
    }
    match req.header(TOKEN_HEADER) {
        Some(given) if same_token(given, &state.token) => Ok(()),
        _ => Err(Response::error(
            401,
            "this needs the preview's access token: open the address `montana preview` printed, with its ?token=...",
        )),
    }
}

fn open_browser(url: &str) {
    #[cfg(target_os = "macos")]
    let mut cmd = std::process::Command::new("open");
    #[cfg(target_os = "windows")]
    let mut cmd = {
        let mut c = std::process::Command::new("cmd");
        c.args(["/C", "start", ""]);
        c
    };
    #[cfg(not(any(target_os = "macos", target_os = "windows")))]
    let mut cmd = std::process::Command::new("xdg-open");
    cmd.arg(url)
        .stdin(std::process::Stdio::null())
        .stdout(std::process::Stdio::null())
        .stderr(std::process::Stdio::null());
    if cmd.spawn().is_err() {
        println!("Open {url} in your browser.");
    }
}

/// Route one request.
pub fn handle(state: &PreviewState, req: Request) -> Response {
    if let Err(resp) = check_token(state, &req) {
        return resp;
    }
    let js = "text/javascript; charset=utf-8";
    let css = "text/css; charset=utf-8";
    match (req.method.as_str(), req.path.as_str()) {
        ("GET", "/") | ("GET", "/index.html") => html_page(),
        ("GET", "/app.js") => Response::new(200, js, APP_JS),
        ("GET", "/graph.js") => Response::new(200, js, GRAPH_JS),
        ("GET", "/groups.js") => Response::new(200, js, GROUPS_JS),
        ("GET", "/pull.js") => Response::new(200, js, PULL_JS),
        ("GET", "/read.js") => Response::new(200, js, READ_JS),
        ("GET", "/style.css") => Response::new(200, css, STYLE_CSS),
        ("GET", "/terminal.html") => terminal_page(),
        ("GET", "/terminal.js") => Response::new(200, js, TERMINAL_JS),
        ("GET", "/vendor/xterm.js") => Response::new(200, js, XTERM_JS),
        ("GET", "/vendor/xterm.css") => Response::new(200, css, XTERM_CSS),
        ("GET", "/vendor/addon-fit.js") => Response::new(200, js, XTERM_FIT_JS),
        ("GET", "/favicon.ico") => Response::new(204, "text/plain", ""),
        ("GET", "/api/ping") => Response::json(
            200,
            &json!({ "ok": true, "app": "montana-preview", "graph_path": state.graph_path.display().to_string() }),
        ),
        ("GET", "/api/state") => api_state(state),
        ("GET", "/api/stamp") => Response::json(200, &json!({ "ok": true, "stamp": file_stamp(&state.graph_path) })),
        ("GET", "/api/updates") => api_updates(state, &req),
        ("GET", "/api/working") => api_working_get(state),
        ("GET", "/api/groups") => api_groups(state),
        ("GET", "/api/term/list") => api_term_list(state),
        ("GET", "/api/term/read") => api_term_read(state, &req),
        (
            "POST",
            path @ ("/api/eval" | "/api/stop" | "/api/checks" | "/api/save" | "/api/export" | "/api/push" | "/api/working" | "/api/file"
            | "/api/groups/save" | "/api/term/new" | "/api/term/input" | "/api/term/resize" | "/api/term/close"),
        ) => {
            if let Err(resp) = check_post(state, &req) {
                return resp;
            }
            match path {
                "/api/eval" => api_eval(state, &req),
                "/api/stop" => api_stop(state, &req),
                "/api/checks" => api_checks(state, &req),
                "/api/save" => api_save(state, &req),
                "/api/export" => api_export(state, &req),
                "/api/push" => api_push(state, &req),
                "/api/working" => api_working_set(state, &req),
                "/api/file" => api_file(state, &req),
                "/api/groups/save" => api_groups_save(state, &req),
                "/api/term/new" => api_term_new(state, &req),
                "/api/term/input" => api_term_input(state, &req),
                "/api/term/resize" => api_term_resize(state, &req),
                _ => api_term_close(state, &req),
            }
        }
        (
            _,
            "/" | "/index.html" | "/app.js" | "/graph.js" | "/groups.js" | "/pull.js" | "/read.js" | "/style.css" | "/terminal.html" | "/terminal.js" | "/vendor/xterm.js"
            | "/vendor/xterm.css" | "/vendor/addon-fit.js" | "/api/ping" | "/api/state" | "/api/stamp"
            | "/api/updates" | "/api/groups" | "/api/term/list" | "/api/term/read",
        ) => Response::error(405, "method not allowed"),
        (
            _,
            "/api/eval" | "/api/stop" | "/api/checks" | "/api/save" | "/api/export" | "/api/push" | "/api/working" | "/api/file" | "/api/groups/save"
            | "/api/term/new" | "/api/term/input" | "/api/term/resize" | "/api/term/close",
        ) => Response::error(405, "method not allowed"),
        _ => Response::error(404, "not found"),
    }
}

fn html_page() -> Response {
    Response::new(200, "text/html; charset=utf-8", INDEX_HTML).with_header(
        "Content-Security-Policy",
        "default-src 'none'; script-src 'self'; style-src 'self'; img-src 'self' data: blob:; connect-src 'self'; frame-src 'self'; base-uri 'none'; form-action 'none'; frame-ancestors 'none'",
    )
}

/// The terminal panel, framed by the main page. xterm.js adds `<style>` elements for its
/// layout and colours, so this page alone allows inline styles; scripts stay limited to this
/// server's own files. Being a separate page also keeps the main page's shortcuts (F, E,
/// Ctrl+S, Ctrl+Z) out of the terminal.
fn terminal_page() -> Response {
    Response::new(200, "text/html; charset=utf-8", TERMINAL_HTML).with_header(
        "Content-Security-Policy",
        "default-src 'none'; script-src 'self'; style-src 'self' 'unsafe-inline'; font-src 'self' data:; img-src 'self' data:; connect-src 'self'; base-uri 'none'; form-action 'none'; frame-ancestors 'self'",
    )
}

/// A POST must carry JSON (which a page on another site cannot send without asking first) and,
/// when the browser names its origin, come from this page.
fn check_post(state: &PreviewState, req: &Request) -> Result<(), Response> {
    let is_json = req
        .header("content-type")
        .is_some_and(|ct| ct.split(';').next().unwrap_or("").trim().eq_ignore_ascii_case("application/json"));
    if !is_json {
        return Err(Response::error(415, "requests must be sent as application/json"));
    }
    if let Some(origin) = req.header("origin") {
        // Browsers leave out port 80 in the origin.
        let ok = ["127.0.0.1", "localhost", "[::1]"].iter().any(|h| {
            origin == format!("http://{h}:{}", state.port) || (state.port == 80 && origin == format!("http://{h}"))
        });
        if !ok {
            return Err(Response::error(403, "requests must come from the preview page"));
        }
    }
    Ok(())
}

/// Identifies the file's current contents (modified time, size and a hash of the bytes), to
/// notice changes on disk. The hash catches an edit that keeps the size within a coarse
/// modified-time step (2 s on FAT, 1 s on some network shares).
pub fn file_stamp(path: &Path) -> Option<String> {
    let meta = fs::metadata(path).ok()?;
    let modified = meta
        .modified()
        .ok()
        .and_then(|t| t.duration_since(UNIX_EPOCH).ok())
        .map_or(0, |d| d.as_nanos());
    let bytes = fs::read(path).ok()?;
    let mut hasher = DefaultHasher::new();
    hasher.write(&bytes);
    Some(format!("{modified}-{}-{:016x}", bytes.len(), hasher.finish()))
}

fn api_state(state: &PreviewState) -> Response {
    let text = match fs::read_to_string(&state.graph_path) {
        Ok(t) => t,
        Err(e) => return Response::error(500, &format!("failed to read '{}': {e}", state.graph_path.display())),
    };
    let file_name = state
        .graph_path
        .file_name()
        .map(|n| n.to_string_lossy().into_owned())
        .unwrap_or_default();
    Response::json(
        200,
        &json!({
            "ok": true,
            "path": state.graph_path.display().to_string(),
            "file_name": file_name,
            "text": text,
            "stamp": file_stamp(&state.graph_path),
            "catalog": state.registry.catalog(),
            "text_inputs": state.texts.lock().unwrap_or_else(PoisonError::into_inner).iter().map(|(ep, t)| json!({ "endpoint": ep, "bytes": t.len() })).collect::<Vec<_>>(),
            "terminal": state.terminals.is_some(),
        }),
    )
}

// ---------------------------------------------------------------------------------------------
// Live updates from MCP
// ---------------------------------------------------------------------------------------------

fn api_updates(state: &PreviewState, req: &Request) -> Response {
    let since = match req.query.get("since") {
        None => None,
        Some(raw) => match raw.parse::<u64>() {
            Ok(n) => Some(n),
            Err(_) => return Response::error(400, &format!("bad 'since' {raw:?}")),
        },
    };
    let (seq, update) = state.live.wait_after(since, LONG_POLL);
    Response::json(200, &json!({ "ok": true, "seq": seq, "update": update }))
}

#[derive(Deserialize)]
struct PushRequest {
    /// The graph as JSON text (kept as written), or ...
    #[serde(default)]
    graph_text: Option<String>,
    /// ... as a JSON object.
    #[serde(default)]
    graph: Option<JsonValue>,
    #[serde(default)]
    source: Option<String>,
    #[serde(default)]
    note: Option<String>,
}

/// Show a graph in every open window (from Montana's MCP server).
fn api_push(state: &PreviewState, req: &Request) -> Response {
    let body: PushRequest = match serde_json::from_slice(&req.body) {
        Ok(b) => b,
        Err(e) => return Response::error(400, &format!("bad request: {e}")),
    };
    let text = match (body.graph_text, body.graph) {
        (Some(text), _) => text,
        (None, Some(graph)) => serde_json::to_string_pretty(&graph).unwrap_or_default(),
        (None, None) => return Response::error(400, "send the graph as 'graph_text' or 'graph'"),
    };
    if let Err(e) = serde_json::from_str::<GraphDoc>(&text) {
        return Response::error(422, &format!("not shown: the graph is not valid JSON for Montana: {e}"));
    }
    let clip = |s: String, n: usize| s.chars().take(n).collect::<String>();
    let source = clip(body.source.unwrap_or_else(|| "mcp".into()), 40);
    let note = body.note.map(|n| clip(n, 300)).filter(|n| !n.trim().is_empty());
    let seq = state.live.push(text, source, note);
    Response::json(
        200,
        &json!({
            "ok": true,
            "seq": seq,
            "page_open": state.live.page_open(),
            "graph_path": state.graph_path.display().to_string(),
        }),
    )
}

#[derive(Deserialize)]
struct WorkingRequest {
    text: String,
    #[serde(default)]
    unsaved: bool,
}

#[derive(Deserialize)]
struct FileRequest {
    /// The input to load the file into, as `node.port`.
    endpoint: String,
    /// The file's contents as a `data:...;base64,` URL (as the browser reads a picked file).
    data_url: String,
}

/// A file picked in the window (the Open file button of an import node): kept here and loaded
/// into its input for every run, like `--file`, so saving keeps it out of the graph.
fn api_file(state: &PreviewState, req: &Request) -> Response {
    let body: FileRequest = match serde_json::from_slice(&req.body) {
        Ok(b) => b,
        Err(e) => return Response::error(400, &format!("bad request: {e}")),
    };
    if algo_graph::Endpoint::parse(&body.endpoint).is_none() {
        return Response::error(400, &format!("'{}' is not a node.port endpoint", body.endpoint));
    }
    if !body.data_url.starts_with("data:") {
        return Response::error(400, "send the file as a data: URL");
    }
    let bytes = match algo_core::import::file_bytes(&body.data_url) {
        Ok(b) => b.into_owned(),
        Err(e) => return Response::error(400, &e.to_string()),
    };
    let text = text_inputs::file_text_of(bytes);
    let len = text.len();
    let mut texts = state.texts.lock().unwrap_or_else(PoisonError::into_inner);
    texts.retain(|(ep, _)| *ep != body.endpoint);
    texts.push((body.endpoint, text));
    Response::json(200, &json!({ "ok": true, "bytes": len }))
}

/// The groups saved for other graphs. Each comes with its file as text, which keeps whole numbers
/// written as `2.0` apart from `2` for the page.
fn api_groups(state: &PreviewState) -> Response {
    let Some(dir) = &state.groups_dir else {
        return Response::json(200, &json!({ "ok": true, "dir": null, "groups": [], "notes": [] }));
    };
    let (saved, notes) = saved_groups::list(dir, &state.registry);
    let groups: Vec<JsonValue> = saved
        .iter()
        .map(|s| json!({ "name": s.file.group, "meta": s.meta, "text": serde_json::to_string(&s.file).unwrap_or_default() }))
        .collect();
    Response::json(200, &json!({ "ok": true, "dir": dir.display().to_string(), "groups": groups, "notes": notes }))
}

#[derive(Deserialize)]
struct SaveGroupRequest {
    /// The group's file as JSON text.
    text: String,
    #[serde(default)]
    replace: bool,
}

/// Save a group of the window's graph for other graphs. Another version under the same name is
/// only replaced when asked (409 otherwise).
fn api_groups_save(state: &PreviewState, req: &Request) -> Response {
    let body: SaveGroupRequest = match serde_json::from_slice(&req.body) {
        Ok(b) => b,
        Err(e) => return Response::error(400, &format!("bad request: {e}")),
    };
    let file: algo_graph::groups::GroupFile = match serde_json::from_str(&body.text) {
        Ok(f) => f,
        Err(e) => return Response::error(422, &format!("not saved: {e}")),
    };
    let Some(dir) = &state.groups_dir else {
        return Response::error(422, &saved_groups::dir().err().unwrap_or_default());
    };
    let _saving = state.save_lock.lock().unwrap_or_else(PoisonError::into_inner);
    match saved_groups::save(dir, &file, body.replace, &state.registry) {
        Ok((Kept::Taken, path)) => Response::json(
            409,
            &json!({ "ok": false, "error": format!("another version of '{}' is saved already", file.group), "path": path.display().to_string() }),
        ),
        Ok((kept, path)) => Response::json(
            200,
            &json!({ "ok": true, "same": kept == Kept::Same, "path": path.display().to_string() }),
        ),
        Err(e) => Response::error(422, &e),
    }
}

/// The page reports the graph it shows after each change.
fn api_working_set(state: &PreviewState, req: &Request) -> Response {
    let body: WorkingRequest = match serde_json::from_slice(&req.body) {
        Ok(b) => b,
        Err(e) => return Response::error(400, &format!("bad request: {e}")),
    };
    state.live.set_working(Working { text: body.text, unsaved: body.unsaved });
    Response::json(200, &json!({ "ok": true }))
}

/// The graph the window shows, or the file's when no window has reported one.
fn api_working_get(state: &PreviewState) -> Response {
    let path = state.graph_path.display().to_string();
    if let Some(w) = state.live.working() {
        return Response::json(
            200,
            &json!({ "ok": true, "source": "window", "text": w.text, "unsaved": w.unsaved, "graph_path": path }),
        );
    }
    match fs::read_to_string(&state.graph_path) {
        Ok(text) => Response::json(
            200,
            &json!({ "ok": true, "source": "file", "text": text, "unsaved": false, "graph_path": path }),
        ),
        Err(e) => Response::error(500, &format!("failed to read '{path}': {e}")),
    }
}

// ---------------------------------------------------------------------------------------------
// Terminals
// ---------------------------------------------------------------------------------------------

fn terminals(state: &PreviewState) -> Result<&Terminals, Response> {
    state
        .terminals
        .as_ref()
        .ok_or_else(|| Response::error(403, "terminals are off: this preview was started with --no-terminal"))
}

fn term_error(e: String) -> Response {
    let status = if e.starts_with("there is no terminal") { 404 } else { 422 };
    Response::error(status, &e)
}

fn api_term_list(state: &PreviewState) -> Response {
    match terminals(state) {
        Ok(t) => Response::json(200, &json!({ "ok": true, "terminals": t.list() })),
        Err(resp) => resp,
    }
}

#[derive(Deserialize)]
struct TermSize {
    #[serde(default)]
    id: u64,
    #[serde(default = "default_cols")]
    cols: u16,
    #[serde(default = "default_rows")]
    rows: u16,
}

fn default_cols() -> u16 {
    100
}

fn default_rows() -> u16 {
    30
}

/// Start the user's shell in the graph's folder, with what an AI tool's MCP server needs to
/// find this window in its environment.
fn api_term_new(state: &PreviewState, req: &Request) -> Response {
    let terms = match terminals(state) {
        Ok(t) => t,
        Err(resp) => return resp,
    };
    let size: TermSize = match serde_json::from_slice(&req.body) {
        Ok(b) => b,
        Err(e) => return Response::error(400, &format!("bad request: {e}")),
    };
    let graph = crate::paths::canonicalize(&state.graph_path).unwrap_or_else(|_| state.graph_path.clone());
    let cwd = graph
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .map(Path::to_path_buf)
        .or_else(|| std::env::current_dir().ok())
        .unwrap_or_else(|| PathBuf::from("."));
    let spawn = Spawn {
        program: None,
        cwd,
        env: vec![
            (link::ENV_URL.into(), state.url()),
            (link::ENV_TOKEN.into(), state.token.clone()),
            ("MONTANA_GRAPH".into(), graph.display().to_string()),
        ],
        cols: size.cols,
        rows: size.rows,
    };
    match terms.spawn(spawn) {
        Ok(id) => Response::json(200, &json!({ "ok": true, "id": id, "terminals": terms.list() })),
        Err(e) => Response::error(422, &e),
    }
}

#[derive(Deserialize)]
struct TermInput {
    id: u64,
    data: String,
}

fn api_term_input(state: &PreviewState, req: &Request) -> Response {
    let terms = match terminals(state) {
        Ok(t) => t,
        Err(resp) => return resp,
    };
    let body: TermInput = match serde_json::from_slice(&req.body) {
        Ok(b) => b,
        Err(e) => return Response::error(400, &format!("bad request: {e}")),
    };
    if body.data.len() > MAX_INPUT_BYTES {
        return Response::error(413, "too much input at once");
    }
    match terms.input(body.id, body.data.as_bytes()) {
        Ok(()) => Response::json(200, &json!({ "ok": true })),
        Err(e) => term_error(e),
    }
}

fn api_term_resize(state: &PreviewState, req: &Request) -> Response {
    let terms = match terminals(state) {
        Ok(t) => t,
        Err(resp) => return resp,
    };
    let body: TermSize = match serde_json::from_slice(&req.body) {
        Ok(b) => b,
        Err(e) => return Response::error(400, &format!("bad request: {e}")),
    };
    match terms.resize(body.id, body.cols, body.rows) {
        Ok(()) => Response::json(200, &json!({ "ok": true })),
        Err(e) => term_error(e),
    }
}

#[derive(Deserialize)]
struct TermId {
    id: u64,
}

fn api_term_close(state: &PreviewState, req: &Request) -> Response {
    let terms = match terminals(state) {
        Ok(t) => t,
        Err(resp) => return resp,
    };
    let body: TermId = match serde_json::from_slice(&req.body) {
        Ok(b) => b,
        Err(e) => return Response::error(400, &format!("bad request: {e}")),
    };
    match terms.close(body.id) {
        Ok(()) => Response::json(200, &json!({ "ok": true, "terminals": terms.list() })),
        Err(e) => term_error(e),
    }
}

/// New output of the page's terminals, all in one long poll (`?terms=ID:OFFSET,ID:OFFSET`), so
/// that a page with many terminals still holds one waiting connection. Waits until one of them
/// has news. Each terminal with news comes back with its output from that offset (base64) and
/// the offset to read from next; once its program ended and all its output was read, its exit
/// code; or `gone` once it was closed.
fn api_term_read(state: &PreviewState, req: &Request) -> Response {
    let terms = match terminals(state) {
        Ok(t) => t,
        Err(resp) => return resp,
    };
    let Some(wants) = req.query.get("terms").and_then(|raw| term_offsets(raw)) else {
        return Response::error(400, "give the terminals to read as ?terms=ID:OFFSET,ID:OFFSET");
    };
    let news: Vec<JsonValue> = terms
        .read(&wants, LONG_POLL)
        .into_iter()
        .map(|(id, chunk)| match chunk {
            None => json!({ "id": id, "gone": true }),
            Some(c) => json!({
                "id": id,
                "data": BASE64.encode(&c.bytes),
                "next": c.next,
                "dropped": c.dropped,
                "exit_code": c.exit_code,
            }),
        })
        .collect();
    Response::json(200, &json!({ "ok": true, "terminals": news }))
}

/// `ID:OFFSET,ID:OFFSET` as pairs; `None` when empty or malformed.
fn term_offsets(raw: &str) -> Option<Vec<(u64, u64)>> {
    raw.split(',')
        .map(|pair| {
            let (id, since) = pair.split_once(':')?;
            Some((id.trim().parse().ok()?, since.trim().parse().ok()?))
        })
        .collect()
}

#[derive(Deserialize)]
struct EvalRequest {
    graph: JsonValue,
    #[serde(default)]
    preview: Vec<String>,
    /// `"binary"` for the binary answer (see [`scene::encode_binary`]); JSON otherwise.
    #[serde(default)]
    format: Option<String>,
    /// Layer keys the page already holds (binary answers only): those layers come without arrays.
    #[serde(default)]
    have: Vec<String>,
    /// Coarse solids, lattices and pipes, for quick redraws while a slider is dragged.
    #[serde(default)]
    draft: bool,
    /// Answer before big meshes are checked: the outputs still without statistics come in
    /// `unchecked`, for `/api/checks`.
    #[serde(default)]
    checks_later: bool,
    /// The `form_find` nodes whose points the window shows for pulling (binary answers only).
    #[serde(default)]
    points_of: Vec<String>,
    /// The one whose points are being dragged: this run is a frame of the drag.
    #[serde(default)]
    pulling: Option<String>,
    /// A name for this run, by which `/api/stop` can end it.
    #[serde(default)]
    run: Option<String>,
}

/// Parse a graph sent by the page and load the `--text` files into it.
fn parse_graph(state: &PreviewState, graph: JsonValue) -> Result<GraphDoc, Response> {
    let mut doc: GraphDoc = serde_json::from_value(graph)
        .map_err(|e| Response::json(200, &json!({ "ok": false, "error": format!("the graph is not valid: {e}") })))?;
    let texts = state.texts.lock().unwrap_or_else(PoisonError::into_inner).clone();
    text_inputs::inject_loaded(&mut doc, &texts)
        .map_err(|e| Response::json(200, &json!({ "ok": false, "error": e })))?;
    Ok(doc)
}

fn eval_error_json(err: &GraphError) -> JsonValue {
    match err {
        GraphError::Validation(report) => json!({
            "ok": false,
            "error": "the graph has problems to fix before it can run",
            "issues": report.issues,
        }),
        GraphError::Eval { node_id, op, message } => json!({
            "ok": false,
            "error": format!("node '{node_id}' ({op}) could not run"),
            "node_id": node_id,
            "op": op,
            "message": message,
        }),
        other => json!({ "ok": false, "error": other.to_string() }),
    }
}

/// A graph as the window runs it.
struct Shown {
    /// With what the window shows among its outputs.
    doc: GraphDoc,
    /// The graph's own outputs.
    declared: Vec<String>,
    /// Node outputs the user turned on in the window, on top of those.
    previews: Vec<String>,
    /// Outputs inside a group node, as `group_node/inner_node.port`: read back after the run.
    inside: Vec<Endpoint>,
    notes: Vec<String>,
}

fn graph_to_show(state: &PreviewState, graph: JsonValue, preview: Vec<String>) -> Result<Shown, Response> {
    let mut doc = parse_graph(state, graph)?;
    let mut notes = Vec::new();
    let mut previews: Vec<String> = Vec::new();
    let mut inside: Vec<Endpoint> = Vec::new();
    let mut group_outputs: BTreeSet<String> = BTreeSet::new();
    // With the graph's groups, whose outputs can be shown like any node's.
    let registry = algo_graph::groups::scoped_registry(&doc, &state.registry);
    for raw in preview.into_iter().take(MAX_PREVIEW_ENDPOINTS) {
        // The port is checked too: once previewed endpoints join the declared outputs, one the
        // node no longer has (its op changed on disk) would fail the whole graph's validation.
        let known = Endpoint::parse(&raw).is_some_and(|ep| {
            doc.nodes.iter().any(|n| {
                n.id == ep.node_id
                    && registry
                        .get(&n.op)
                        .is_some_and(|op| op.meta().outputs.iter().any(|p| p.name == ep.port))
            })
        });
        let in_group = || {
            Endpoint::parse(&raw).filter(|ep| {
                doc.nodes.iter().any(|n| {
                    algo_graph::groups::group_name(&n.op).is_some()
                        && ep.node_id.strip_prefix(n.id.as_str()).is_some_and(|rest| rest.starts_with('/'))
                })
            })
        };
        if !known && let Some(ep) = in_group() {
            // The group node itself has to run for its inside to.
            let runs = doc.nodes.iter().find(|n| ep.node_id.strip_prefix(n.id.as_str()).is_some_and(|r| r.starts_with('/')));
            let first = runs.and_then(|n| Some((n, registry.get(&n.op)?.meta().outputs.into_iter().next()?)));
            group_outputs.extend(first.map(|(n, port)| format!("{}.{}", n.id, port.name)));
            if !inside.contains(&ep) {
                inside.push(ep);
            }
        } else if !known {
            notes.push(format!("'{raw}' is not a node output in this graph, so it is not shown"));
        } else if !previews.contains(&raw) && !doc.outputs.contains(&raw) {
            previews.push(raw);
        }
    }
    drop(registry);
    let declared = doc.outputs.clone();
    // With declared outputs only the nodes they need run, so the previewed ones join them for
    // this run. Without, every node runs already.
    if !declared.is_empty() {
        doc.outputs.extend(previews.iter().cloned());
        group_outputs.retain(|ep| !doc.outputs.contains(ep));
        doc.outputs.extend(group_outputs);
    }
    Ok(Shown { doc, declared, previews, inside, notes })
}

fn api_eval(state: &PreviewState, req: &Request) -> Response {
    let mut body: EvalRequest = match serde_json::from_slice(&req.body) {
        Ok(b) => b,
        Err(e) => return Response::error(400, &format!("bad request: {e}")),
    };
    let under_way = state.runs.begin(body.run.take());
    match eval_and_show(state, body, &under_way.run) {
        Ok(response) => response,
        // Nothing is wrong, and nothing came of it: the page runs its newer graph.
        Err(Ended) => Response::json(200, &json!({ "ok": false, "stopped": true })),
    }
}

/// A run was ended by `/api/stop`. Whatever was done by then is kept for the next.
struct Ended;

fn eval_and_show(state: &PreviewState, body: EvalRequest, run: &Run) -> Result<Response, Ended> {
    let Shown { doc, declared, previews, inside, mut notes } = match graph_to_show(state, body.graph, body.preview) {
        Ok(shown) => shown,
        Err(resp) => return Ok(resp),
    };
    let detail = if body.draft { Detail::Draft } else { Detail::Full };
    let started = Instant::now();
    let (result, eval_cache, settled) = match &body.pulling {
        Some(node) => state.evaluate_frame(&doc, node, run),
        None => {
            let (result, cache) = state.evaluate(&doc, detail, run);
            (result, cache, true)
        }
    };
    let eval_ms = started.elapsed().as_secs_f64() * 1000.0;
    let (nodes_run, nodes_reused) = (eval_cache.ran().len(), eval_cache.reused().len());
    let out = match result {
        Ok(out) => out,
        Err(err) => {
            state.keep_eval_cache(eval_cache);
            if matches!(err, GraphError::Stopped) {
                return Err(Ended);
            }
            let mut payload = eval_error_json(&err);
            payload["eval_ms"] = json!(eval_ms);
            return Ok(Response::json(200, &payload));
        }
    };

    let declared_outputs: Vec<(String, DataTree<Value>)> = if declared.is_empty() {
        out.outputs.clone()
    } else {
        out.outputs.iter().filter(|(ep, _)| declared.contains(ep)).cloned().collect()
    };
    let mut preview_outputs: Vec<(String, DataTree<Value>)> = previews
        .iter()
        .filter(|ep| !declared_outputs.iter().any(|(d, _)| d == *ep))
        .map(|ep| {
            let e = Endpoint::parse(ep).expect("checked above");
            let tree = out.values.get(&(e.node_id, e.port)).cloned().unwrap_or_default();
            (ep.clone(), tree)
        })
        .collect();
    let mut inside_signatures: BTreeMap<String, u64> = BTreeMap::new();
    for ep in inside {
        let raw = format!("{}.{}", ep.node_id, ep.port);
        match eval_cache.output_inside(&ep.node_id, &ep.port) {
            Some((tree, sig)) => {
                inside_signatures.insert(raw.clone(), sig);
                preview_outputs.push((raw, tree.clone()));
            }
            None => notes.push(format!(
                "'{raw}' is not shown: none of its group's outputs needs it, or the group runs inside a loop"
            )),
        }
    }

    let built = Instant::now();
    let mut scene_cache = std::mem::take(&mut *state.scene_cache.lock().unwrap_or_else(PoisonError::into_inner));
    let mut scene = SceneBuilder::new(&mut scene_cache, detail);
    let signature = |ep: &str| {
        inside_signatures
            .get(ep)
            .copied()
            .or_else(|| Endpoint::parse(ep).and_then(|e| eval_cache.signature(&e.node_id)))
    };
    // What is shown of an output is work on its node, and ends with the run too.
    let step = |ep: &str, sig: Option<u64>| {
        let sig = sig.unwrap_or_default();
        Step { node: Endpoint::parse(ep).map(|e| e.node_id).unwrap_or_default(), signature: sig, in_full: sig }
    };
    let outputs = declared_outputs.iter().map(|o| (o, "output"));
    let added = outputs.chain(preview_outputs.iter().map(|o| (o, "preview"))).try_for_each(|((ep, tree), source)| {
        let sig = signature(ep);
        run.work(step(ep, sig), || scene.add(ep, source, tree, sig))
    });
    let built_scene = match added {
        Ok(()) => Some(scene.finish()),
        Err(_) => {
            scene.give_up();
            None
        }
    };
    *state.scene_cache.lock().unwrap_or_else(PoisonError::into_inner) = scene_cache;
    let Some((layers, origin, budget, layers_reused)) = built_scene else {
        state.keep_eval_cache(eval_cache);
        return Err(Ended);
    };
    let layers_ms = built.elapsed().as_secs_f64() * 1000.0;

    // The Outputs summaries. A solid's statistics take a full tessellation, so each is kept for
    // as long as its node is unchanged; while dragging, changed ones get a quick summary. So do
    // big ones when the page asks for their checks later.
    let reported = Instant::now();
    let mut kept = std::mem::take(&mut *state.summaries.lock().unwrap_or_else(PoisonError::into_inner));
    let mut next_kept = BTreeMap::new();
    let mut unchecked = Vec::new();
    let big = |ep: &str, tree: &DataTree<Value>| {
        let triangles = |l: &scene::Layer| l.mesh.as_ref().map_or(0, |m| m.indices.len() / 3);
        tree.iter_items().any(|v| matches!(v, Value::Mesh(_) | Value::Brep(_)))
            && layers.iter().any(|l| l.endpoint == ep && (l.cut || triangles(l) > CHECK_AT_ONCE))
    };
    let at_hand = |ep: &str, sig: u64| Endpoint::parse(ep).is_some_and(|e| eval_cache.output_at(&e, sig).is_some());
    let mut summarize = |outputs: &[(String, DataTree<Value>)]| -> Result<Vec<OutputSummary>, GraphError> {
        outputs
            .iter()
            .map(|(ep, tree)| match signature(ep).map(|sig| (ep.clone(), sig)) {
                Some(key) => {
                    let found = kept.remove(&key).or_else(|| next_kept.get(&key).cloned());
                    let s = match found {
                        Some(s) => s,
                        None if body.draft => return Ok(OutputSummary::of(ep, tree, false)),
                        None if body.checks_later && big(ep, tree) && at_hand(ep, key.1) => {
                            unchecked.push(Check { endpoint: key.0, signature: format!("{:016x}", key.1) });
                            return Ok(OutputSummary::of(ep, tree, false));
                        }
                        None => run.work(step(ep, Some(key.1)), || OutputSummary::of(ep, tree, true))?,
                    };
                    next_kept.insert(key, s.clone());
                    Ok(s)
                }
                None => run.work(step(ep, None), || OutputSummary::of(ep, tree, !body.draft)),
            })
            .collect()
    };
    let summarized = summarize(&declared_outputs).and_then(|d| Ok((d, summarize(&preview_outputs)?)));
    // The page shows its own list of notes, which these go in too.
    notes.extend(out.notes());
    if summarized.is_err() {
        // The next run may still need those this one had not come to.
        next_kept.append(&mut kept);
    }
    {
        // What is there now was checked for another request in the meantime.
        let mut summaries = state.summaries.lock().unwrap_or_else(PoisonError::into_inner);
        next_kept.append(&mut summaries);
        *summaries = next_kept;
    }
    let Ok((outputs, preview_report)) = summarized else {
        state.keep_eval_cache(eval_cache);
        return Err(Ended);
    };
    let report = InspectionReport {
        graph_name: doc.name.clone(),
        node_count: doc.nodes.len(),
        wire_count: doc.wires.len(),
        eval_order: out.eval_order.clone(),
        skipped_nodes: out.skipped_nodes.clone(),
        notes: Vec::new(),
        outputs,
    };
    let particles: Vec<_> = body.points_of.iter().filter_map(|node| pull::particles(&doc, node, &out, &eval_cache)).collect();
    state.keep_eval_cache(eval_cache);
    let report_ms = reported.elapsed().as_secs_f64() * 1000.0;

    let mut payload = json!({
        "ok": true,
        "eval_ms": eval_ms,
        "triangles": budget.triangles,
        "origin": origin,
        "draft": body.draft,
        "settled": settled,
        "report": report,
        "preview_report": preview_report,
        "unchecked": unchecked,
        "notes": notes,
        "timing": {
            "eval_ms": eval_ms,
            "layers_ms": layers_ms,
            "report_ms": report_ms,
            "nodes_run": nodes_run,
            "nodes_reused": nodes_reused,
            "layers_reused": layers_reused,
        },
    });
    Ok(if body.format.as_deref() == Some("binary") {
        let have: BTreeSet<String> = body.have.into_iter().collect();
        Response::new(
            200,
            "application/octet-stream",
            encode_binary(payload, &layers, &have, &particles),
        )
    } else {
        payload["layers"] = json!(layers);
        Response::json(200, &payload)
    })
}

#[derive(Deserialize)]
struct StopRequest {
    /// The run that is outdated, by the name its request gave it.
    run: String,
    /// The graph that replaces its graph, if any, with what the window shows of it.
    #[serde(default)]
    graph: Option<JsonValue>,
    #[serde(default)]
    preview: Vec<String>,
    /// The next run is for a quick look.
    #[serde(default)]
    draft: bool,
}

/// The page's graph changed while a run or a check of the last one is under way. That ends, but for
/// what the newer graph needs as well, so an edit at the end of a graph doesn't undo slow work at
/// its start.
fn api_stop(state: &PreviewState, req: &Request) -> Response {
    let body: StopRequest = match serde_json::from_slice(&req.body) {
        Ok(b) => b,
        Err(e) => return Response::error(400, &format!("bad request: {e}")),
    };
    let newer = body.graph.and_then(|graph| graph_to_show(state, graph, body.preview).ok());
    let wanted = newer.map(|shown| Wanted::by(&shown.doc, &state.registry, body.draft));
    state.runs.outdated(&body.run, wanted.unwrap_or_default());
    Response::json(200, &json!({ "ok": true }))
}

/// An output whose mesh is still to be checked, as `/api/eval` names it and `/api/checks` takes it.
#[derive(Deserialize, Serialize)]
struct Check {
    endpoint: String,
    /// Its node's signature, in hex: 64 bits are too many for a number in the page.
    signature: String,
}

#[derive(Deserialize)]
struct ChecksRequest {
    outputs: Vec<Check>,
    /// A name for these checks, as for a run.
    #[serde(default)]
    run: Option<String>,
}

/// The full summaries of outputs that an evaluation left unchecked. One whose node ran again since
/// gets none: the summary of another model is never given in its place. Nor does one that `/api/stop`
/// ended.
fn api_checks(state: &PreviewState, req: &Request) -> Response {
    let body: ChecksRequest = match serde_json::from_slice(&req.body) {
        Ok(b) => b,
        Err(e) => return Response::error(400, &format!("bad request: {e}")),
    };
    let under_way = state.runs.begin(body.run);
    let check = |Check { endpoint, signature }: &Check| -> Option<OutputSummary> {
        let at = Endpoint::parse(endpoint)?;
        let key = (endpoint.clone(), u64::from_str_radix(signature, 16).ok()?);
        if let Some(known) = state.summaries.lock().unwrap_or_else(PoisonError::into_inner).get(&key) {
            return Some(known.clone());
        }
        // Copied, so that the next evaluation doesn't wait for the check.
        let tree = state.eval_cache.lock().unwrap_or_else(PoisonError::into_inner).output_at(&at, key.1)?.clone();
        let step = Step { node: at.node_id, signature: key.1, in_full: key.1 };
        let summary = under_way.run.work(step, || OutputSummary::of(endpoint, &tree, true)).ok()?;
        state.summaries.lock().unwrap_or_else(PoisonError::into_inner).insert(key, summary.clone());
        Some(summary)
    };
    let outputs: Vec<JsonValue> = body
        .outputs
        .iter()
        .map(|c| json!({ "endpoint": c.endpoint, "summary": check(c) }))
        .collect();
    Response::json(200, &json!({ "ok": true, "outputs": outputs }))
}

#[derive(Deserialize)]
struct SaveRequest {
    /// The graph as the page wrote it out (kept as is, so the file keeps its key order).
    text: String,
    /// The file stamp the page loaded; a save over a newer file needs `force`.
    #[serde(default)]
    base_stamp: Option<String>,
    #[serde(default)]
    force: bool,
}

fn api_save(state: &PreviewState, req: &Request) -> Response {
    let body: SaveRequest = match serde_json::from_slice(&req.body) {
        Ok(b) => b,
        Err(e) => return Response::error(400, &format!("bad request: {e}")),
    };
    if let Err(e) = serde_json::from_str::<GraphDoc>(&body.text) {
        return Response::error(422, &format!("not saved: the graph is not valid JSON for Montana: {e}"));
    }
    // From the stamp check to the rename, one save at a time: each connection has its own thread.
    let _saving = state.save_lock.lock().unwrap_or_else(PoisonError::into_inner);
    let current = file_stamp(&state.graph_path);
    if !body.force && body.base_stamp != current {
        return Response::json(
            409,
            &json!({ "ok": false, "error": "the file changed on disk since it was loaded", "stamp": current }),
        );
    }
    let mut text = body.text;
    if !text.ends_with('\n') {
        text.push('\n');
    }
    if let Err(e) = write_atomic(&state.graph_path, text.as_bytes()) {
        return Response::error(500, &format!("not saved: {e}"));
    }
    Response::json(200, &json!({ "ok": true, "stamp": file_stamp(&state.graph_path) }))
}

/// Write `bytes` to a temporary file next to `path`, then rename it over `path`, so a failed
/// write never leaves a half-written graph. A symlinked graph keeps its link: the file it points
/// to is the one replaced.
pub fn write_atomic(path: &Path, bytes: &[u8]) -> io::Result<()> {
    let target = if fs::symlink_metadata(path).is_ok_and(|m| m.file_type().is_symlink()) {
        fs::canonicalize(path)?
    } else {
        path.to_path_buf()
    };
    let dir = target.parent().filter(|p| !p.as_os_str().is_empty()).unwrap_or(Path::new("."));
    let name = target.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
    let (tmp, mut file) = create_temp(dir, &name)?;
    let written = (|| {
        file.write_all(bytes)?;
        if let Ok(meta) = fs::metadata(&target) {
            file.set_permissions(meta.permissions())?;
        }
        file.sync_all()?;
        drop(file);
        fs::rename(&tmp, &target)
    })();
    if written.is_err() {
        let _ = fs::remove_file(&tmp);
    }
    written
}

/// Create a new temporary file in `dir`, under a name no other save (in this process or another)
/// is using.
fn create_temp(dir: &Path, name: &str) -> io::Result<(PathBuf, File)> {
    static NEXT: AtomicU64 = AtomicU64::new(0);
    let mut tries = 0;
    loop {
        let n = NEXT.fetch_add(1, Ordering::Relaxed);
        let tmp = dir.join(format!(".{name}.montana-preview.{}.{n}.tmp", std::process::id()));
        match OpenOptions::new().write(true).create_new(true).open(&tmp) {
            Ok(file) => return Ok((tmp, file)),
            Err(e) if e.kind() == io::ErrorKind::AlreadyExists && tries < 100 => tries += 1,
            Err(e) => return Err(e),
        }
    }
}

fn api_export(state: &PreviewState, req: &Request) -> Response {
    let kind = match req.query.get("format").map(String::as_str) {
        Some("glb") => ExportKind::Glb,
        Some("stl") => ExportKind::Stl,
        Some("obj") => ExportKind::Obj,
        Some("step" | "stp") => ExportKind::Step,
        Some("dxf") => ExportKind::Dxf,
        Some("svg") => ExportKind::Svg,
        Some("pdf") => ExportKind::Pdf,
        Some("ifc") => ExportKind::Ifc,
        Some("csv") => ExportKind::Csv,
        other => return Response::error(400, &format!("unknown export format {other:?}; use glb, stl, obj, step, dxf, svg, pdf, ifc or csv")),
    };
    let body: EvalRequest = match serde_json::from_slice(&req.body) {
        Ok(b) => b,
        Err(e) => return Response::error(400, &format!("bad request: {e}")),
    };
    let doc = match parse_graph(state, body.graph) {
        Ok(d) => d,
        Err(resp) => return resp.with_status(422),
    };
    let (result, cache) = state.evaluate(&doc, Detail::Full, &Run::new());
    state.keep_eval_cache(cache);
    let out = match result {
        Ok(out) => out,
        Err(err) => return Response::json(422, &eval_error_json(&err)),
    };
    let (bytes, step) = match export_eval_output_bytes(&out, kind, StepRequirement::Auto) {
        Ok(v) => v,
        Err(e) => return Response::error(422, &e),
    };
    let ext = match kind {
        ExportKind::Glb => "glb",
        ExportKind::Stl => "stl",
        ExportKind::Obj => "obj",
        ExportKind::Step => "step",
        ExportKind::Dxf => "dxf",
        ExportKind::Svg => "svg",
        ExportKind::Pdf => "pdf",
        ExportKind::Ifc => "ifc",
        ExportKind::Csv => "csv",
    };
    let stem: String = state
        .graph_path
        .file_stem()
        .map(|s| s.to_string_lossy().into_owned())
        .unwrap_or_else(|| "model".into())
        .chars()
        .map(|c| if c.is_ascii_alphanumeric() || matches!(c, '-' | '_' | '.') { c } else { '_' })
        .collect();
    let content_type = match kind {
        ExportKind::Glb => "model/gltf-binary",
        ExportKind::Obj => "text/plain; charset=utf-8",
        ExportKind::Svg => "image/svg+xml",
        ExportKind::Pdf => "application/pdf",
        ExportKind::Csv => "text/csv; charset=utf-8",
        _ => "application/octet-stream",
    };
    let mut resp = Response::new(200, content_type, bytes)
        .with_header("Content-Disposition", &format!("attachment; filename=\"{stem}.{ext}\""));
    if let Some(step) = step {
        resp = resp
            .with_header("X-Montana-Step-Mode", step.mode)
            .with_header("X-Montana-Step-Faces", &step.faces.to_string());
    }
    if let Some(note) = after_download(&out, kind) {
        // Node names go into it, and a header holds plain characters only.
        let plain: String = note.chars().map(|c| if matches!(c, ' '..='~') { c } else { '?' }).collect();
        resp = resp.with_header("X-Montana-Export-Note", &plain);
    }
    resp
}

#[cfg(test)]
mod tests;
