#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

mod input_win32;
mod tray_ui;

use axum::{
    extract::{
        ws::{Message, WebSocket, WebSocketUpgrade},
        State,
    },
    http::{header, StatusCode},
    response::{Html, IntoResponse, Response},
    routing::get,
    Router,
};
use futures_util::{SinkExt, StreamExt};
use input_win32::{move_mouse_rel, HeldKeys};
use serde::Deserialize;
use std::{
    collections::HashMap,
    net::SocketAddr,
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc, Mutex,
    },
    time::{Duration, Instant},
};
use tokio::{net::UdpSocket, sync::broadcast};
use tray_ui::{make_app_icon_rgba, LiveStats, ServerGuiApp};
use vigem_client::{Client, TargetId, XButtons, XGamepad, Xbox360Wired};

const INDEX_HTML: &str = include_str!("../mobile-app/index.html");
const MANIFEST_JSON: &str = include_str!("../mobile-app/manifest.json");
const SW_JS: &str = include_str!("../mobile-app/sw.js");

const HTTP_PORT: u16 = 8000;
const UDP_CTRL_PORT: u16 = 9001;
const GTAV_TELEM_PORT: u16 = 20777;

#[derive(Clone)]
struct RvLiveState {
    mode: u8,
    steer: f32,
    gas: f32,
    brake: f32,
    clutch_active: bool,
    cam_follow_speed: f32,
}

impl Default for RvLiveState {
    fn default() -> Self {
        Self {
            mode: 0,
            steer: 0.0,
            gas: 0.0,
            brake: 0.0,
            clutch_active: false,
            cam_follow_speed: 10.0,
        }
    }
}

struct AppState {
    gamepad: Mutex<Xbox360Wired<Client>>,
    held_keys: Mutex<HeldKeys>,
    rv_active: AtomicBool,
    space_hb_active: AtomicBool,
    rv_state: Mutex<RvLiveState>,
    last_gp_sig: Mutex<Option<[u8; 16]>>,
    tx_events: broadcast::Sender<String>,
    stats: Arc<Mutex<LiveStats>>,
}

#[derive(Deserialize)]
struct TextPacket {
    #[serde(rename = "type")]
    pkt_type: Option<String>,
    t: Option<f64>,
    mode: Option<String>,
    lx: Option<f32>,
    ly: Option<f32>,
    rx: Option<f32>,
    ry: Option<f32>,
    gas: Option<f32>,
    brake: Option<f32>,
    clutch_active: Option<bool>,
    cam_follow_speed: Option<f32>,
    buttons: Option<HashMap<String, bool>>,
    keys: Option<HashMap<String, bool>>,
    mouse_dx: Option<i32>,
    mouse_dy: Option<i32>,
}

/// Maps our 14-bit mobile button mask to ViGEm XUSB button flags.
fn map_button_mask(mask: u16) -> u16 {
    let mut out: u16 = 0;
    if mask & (1 << 0) != 0 { out |= XButtons::A; }
    if mask & (1 << 1) != 0 { out |= XButtons::B; }
    if mask & (1 << 2) != 0 { out |= XButtons::X; }
    if mask & (1 << 3) != 0 { out |= XButtons::Y; }
    if mask & (1 << 4) != 0 { out |= XButtons::LB; }
    if mask & (1 << 5) != 0 { out |= XButtons::RB; }
    if mask & (1 << 6) != 0 { out |= XButtons::LTHUMB; }
    if mask & (1 << 7) != 0 { out |= XButtons::RTHUMB; }
    if mask & (1 << 8) != 0 { out |= XButtons::START; }
    if mask & (1 << 9) != 0 { out |= XButtons::BACK; }
    if mask & (1 << 10) != 0 { out |= XButtons::UP; }
    if mask & (1 << 11) != 0 { out |= XButtons::DOWN; }
    if mask & (1 << 12) != 0 { out |= XButtons::LEFT; }
    if mask & (1 << 13) != 0 { out |= XButtons::RIGHT; }
    out
}

const FERNBUS_KEYS: [&str; 32] = [
    "space", "i", "e", "pgup", "pgdn", "comma", "period", "r",
    "t", "l", "k", "f", "y", "x", "semicolon", "h",
    "f3", "f4", "f7", "f8", "f9", "f10", "f11", "num4",
    "num7", "1", "2", "3", "4", "0", "c", "z",
];

fn apply_binary_packet(state: &Arc<AppState>, buf: &[u8; 16]) {
    let mode = buf[0];
    let flags = buf[1];
    let lx_i = i16::from_le_bytes([buf[2], buf[3]]);
    let ly_i = i16::from_le_bytes([buf[4], buf[5]]);
    let rx_i = i16::from_le_bytes([buf[6], buf[7]]);
    let ry_i = i16::from_le_bytes([buf[8], buf[9]]);
    let gas_u = u16::from_le_bytes([buf[10], buf[11]]);
    let brk_u = u16::from_le_bytes([buf[12], buf[13]]);
    let btn_mask = u16::from_le_bytes([buf[14], buf[15]]);

    let lx = lx_i as f32 / 32767.0;
    let gas = gas_u as f32 / 65535.0;
    let brake = brk_u as f32 / 65535.0;
    let clutch = (flags & 1) != 0;

    {
        let mut rv = state.rv_state.lock().unwrap();
        rv.mode = mode;
        rv.steer = lx;
        rv.gas = gas;
        rv.brake = brake;
        rv.clutch_active = clutch;
    }

    {
        let mut s = state.stats.lock().unwrap();
        s.packets_rx = s.packets_rx.saturating_add(1);
        s.last_udp_pkt = Some(Instant::now());
        s.mode = mode;
        s.lx = lx;
        s.ly = if mode == 3 { 0.0 } else { ly_i as f32 / 32767.0 };
        s.rx = rx_i as f32 / 32767.0;
        s.ry = ry_i as f32 / 32767.0;
        s.gas = gas;
        s.brake = brake;
        s.buttons_mask = if mode == 3 { 0 } else { btn_mask };
    }

    // Only call ViGEm update when gamepad state actually changes
    let mut last_sig = state.last_gp_sig.lock().unwrap();
    let sig_changed = last_sig.as_ref() != Some(buf);
    if sig_changed {
        *last_sig = Some(*buf);
        drop(last_sig);

        let gp_fixed = XGamepad {
            buttons: XButtons {
                raw: if mode == 3 { 0 } else { map_button_mask(btn_mask) },
            },
            left_trigger: (brk_u >> 8) as u8,
            right_trigger: (gas_u >> 8) as u8,
            thumb_lx: lx_i,
            thumb_ly: if mode == 3 { 0 } else { ly_i },
            thumb_rx: rx_i,
            thumb_ry: ry_i,
        };
        let mut target = state.gamepad.lock().unwrap();
        let _ = target.update(&gp_fixed);
    }

    let handbrake_a = (btn_mask & 1) != 0;

    if mode == 2 {
        state.rv_active.store(true, Ordering::Relaxed);
        let mut keys = state.held_keys.lock().unwrap();
        keys.set_state("a", lx < -0.15);
        keys.set_state("d", lx > 0.15);
        keys.set_state("w", gas > 0.15);
        keys.set_state("space", brake > 0.25 || handbrake_a);
        keys.set_state("q", clutch);
    } else if mode == 3 {
        state.rv_active.store(true, Ordering::Relaxed);
        let hi_mask = u16::from_le_bytes([buf[4], buf[5]]) as u32;
        let fb_mask = (btn_mask as u32) | (hi_mask << 16);
        let mut keys = state.held_keys.lock().unwrap();
        for (bit, &key) in FERNBUS_KEYS.iter().enumerate() {
            keys.set_state(key, (fb_mask & (1u32 << bit)) != 0);
        }
    } else {
        if state.rv_active.swap(false, Ordering::Relaxed) {
            state.space_hb_active.store(false, Ordering::Relaxed);
            state.held_keys.lock().unwrap().release_all();
        }
        if mode == 0 {
            let prev = state.space_hb_active.swap(handbrake_a, Ordering::Relaxed);
            if prev != handbrake_a {
                state.held_keys.lock().unwrap().set_state("space", handbrake_a);
            }
        } else if state.space_hb_active.swap(false, Ordering::Relaxed) {
            state.held_keys.lock().unwrap().set_state("space", false);
        }
    }
}

fn reset_outputs(state: &Arc<AppState>) {
    {
        let mut rv = state.rv_state.lock().unwrap();
        rv.steer = 0.0;
        rv.gas = 0.0;
        rv.brake = 0.0;
        rv.clutch_active = false;
    }
    *state.last_gp_sig.lock().unwrap() = None;
    let _ = state.gamepad.lock().unwrap().update(&XGamepad::default());
    state.held_keys.lock().unwrap().release_all();
}

async fn index_handler() -> Html<&'static str> {
    Html(INDEX_HTML)
}

async fn manifest_handler() -> Response {
    (
        StatusCode::OK,
        [(header::CONTENT_TYPE, "application/manifest+json")],
        MANIFEST_JSON,
    )
        .into_response()
}

async fn sw_handler() -> Response {
    (
        StatusCode::OK,
        [(header::CONTENT_TYPE, "application/javascript")],
        SW_JS,
    )
        .into_response()
}

async fn ws_handler(ws: WebSocketUpgrade, State(state): State<Arc<AppState>>) -> Response {
    ws.on_upgrade(|socket| handle_socket(socket, state))
}

async fn handle_socket(socket: WebSocket, state: Arc<AppState>) {
    println!("[+] Phone Controller Connected (Rust Binary 16B + TCP_NODELAY)");
    let (mut sender, mut receiver) = socket.split();
    let mut rx_events = state.tx_events.subscribe();

    // Forward rumble & GTA V telemetry broadcasts to the phone
    let send_task = tokio::spawn(async move {
        while let Ok(msg) = rx_events.recv().await {
            if sender.send(Message::Text(msg)).await.is_err() {
                break;
            }
        }
    });

    let mut last_btn_mask: u16 = 0;

    while let Some(Ok(msg)) = receiver.next().await {
        match msg {
            Message::Binary(bytes) if bytes.len() == 16 => {
                let buf: [u8; 16] = bytes.as_slice().try_into().unwrap();
                apply_binary_packet(&state, &buf);
            }
            Message::Text(txt) => {
                let Ok(pkt) = serde_json::from_str::<TextPacket>(&txt) else {
                    continue;
                };
                if pkt.pkt_type.as_deref() == Some("ping") {
                    let pong = serde_json::json!({ "type": "pong", "t": pkt.t.unwrap_or(0.0) });
                    let _ = state.tx_events.send(pong.to_string());
                    continue;
                }

                let mode_str = pkt.mode.as_deref().unwrap_or("wheel");
                let mode_code = match mode_str {
                    "ps5" => 1,
                    "rv" => 2,
                    _ => 0,
                };
                let lx = pkt.lx.unwrap_or(0.0).clamp(-1.0, 1.0);
                let ly = pkt.ly.unwrap_or(0.0).clamp(-1.0, 1.0);
                let rx = pkt.rx.unwrap_or(0.0).clamp(-1.0, 1.0);
                let ry = pkt.ry.unwrap_or(0.0).clamp(-1.0, 1.0);
                let gas = pkt.gas.unwrap_or(0.0).clamp(0.0, 1.0);
                let brake = pkt.brake.unwrap_or(0.0).clamp(0.0, 1.0);

                {
                    let mut rv = state.rv_state.lock().unwrap();
                    rv.mode = mode_code;
                    rv.steer = lx;
                    rv.gas = gas;
                    rv.brake = brake;
                    if let Some(c) = pkt.clutch_active {
                        rv.clutch_active = c;
                    }
                    if let Some(spd) = pkt.cam_follow_speed {
                        rv.cam_follow_speed = spd;
                    }
                }

                if let Some(btns) = &pkt.buttons {
                    let order = [
                        "A", "B", "X", "Y", "LB", "RB", "LS", "RS",
                        "START", "BACK", "DPAD_UP", "DPAD_DOWN", "DPAD_LEFT", "DPAD_RIGHT",
                    ];
                    let mut mask = 0u16;
                    for (i, name) in order.iter().enumerate() {
                        if *btns.get(*name).unwrap_or(&false) {
                            mask |= 1 << i;
                        }
                    }
                    last_btn_mask = mask;
                }

                let gp = XGamepad {
                    buttons: XButtons {
                        raw: map_button_mask(last_btn_mask),
                    },
                    left_trigger: (brake * 255.0).round() as u8,
                    right_trigger: (gas * 255.0).round() as u8,
                    thumb_lx: (lx * 32767.0).round() as i16,
                    thumb_ly: (ly * 32767.0).round() as i16,
                    thumb_rx: (rx * 32767.0).round() as i16,
                    thumb_ry: (ry * 32767.0).round() as i16,
                };
                let _ = state.gamepad.lock().unwrap().update(&gp);

                if mode_code == 2 {
                    {
                        let mut keys = state.held_keys.lock().unwrap();
                        keys.set_state("a", lx < -0.15);
                        keys.set_state("d", lx > 0.15);
                        keys.set_state("w", gas > 0.15);
                        keys.set_state("space", brake > 0.25);
                        if let Some(kmap) = &pkt.keys {
                            for (k, pressed) in kmap {
                                keys.set_state(k, *pressed);
                            }
                        }
                        let clutch = state.rv_state.lock().unwrap().clutch_active;
                        keys.set_state("q", clutch);
                    }
                    let dx = pkt.mouse_dx.unwrap_or(0);
                    let dy = pkt.mouse_dy.unwrap_or(0);
                    move_mouse_rel(dx, dy);
                } else {
                    state.held_keys.lock().unwrap().release_all();
                }
            }
            Message::Close(_) => break,
            _ => {}
        }
    }

    send_task.abort();
    reset_outputs(&state);
    println!("[-] Phone Controller Disconnected. Gamepad reset.");
}

async fn run_server(stats: Arc<Mutex<LiveStats>>, shutdown: Arc<AtomicBool>) {
    // 1. Connect to ViGEmBus & plug in Virtual Xbox 360 Controller
    let client = match Client::connect() {
        Ok(c) => c,
        Err(e) => {
            stats.lock().unwrap().vigem_error = Some(format!("ViGEmBus connect failed: {e}"));
            return;
        }
    };
    let mut target = Xbox360Wired::new(client, TargetId::XBOX360_WIRED);
    if let Err(e) = target.plugin() {
        stats.lock().unwrap().vigem_error = Some(format!("Virtual Xbox 360 plugin failed: {e}"));
        return;
    }
    if let Err(e) = target.wait_ready() {
        stats.lock().unwrap().vigem_error = Some(format!("Virtual Xbox 360 not ready: {e}"));
        return;
    }
    stats.lock().unwrap().vigem_ready = true;

    let (tx_events, _) = broadcast::channel::<String>(64);

    // Bind Raw 16-Byte UDP Controller Socket (0.0.0.0:9001) up front so rumble can reply on it
    let udp_ctrl_sock = UdpSocket::bind(("0.0.0.0", UDP_CTRL_PORT))
        .await
        .ok()
        .map(|s| {
            #[cfg(windows)]
            unsafe {
                use std::os::windows::io::AsRawSocket;
                use windows_sys::Win32::Networking::WinSock::{setsockopt, IPPROTO_IP, IP_TOS};
                let tos: i32 = 0xB8; // DSCP EF (low-latency Wi-Fi WMM Voice queue)
                setsockopt(
                    s.as_raw_socket() as usize,
                    IPPROTO_IP,
                    IP_TOS,
                    (&tos as *const i32).cast(),
                    std::mem::size_of::<i32>() as i32,
                );
            }
            Arc::new(s)
        });
    stats.lock().unwrap().udp_bound = udp_ctrl_sock.is_some();
    let last_udp_peer: Arc<Mutex<Option<SocketAddr>>> = Arc::new(Mutex::new(None));

    // Register XInput rumble notification -> forward to WebSockets AND native UDP client
    if let Ok(req_notif) = target.request_notification() {
        let tx_rumble = tx_events.clone();
        let udp_sock_rumble = udp_ctrl_sock.clone();
        let udp_peer_rumble = last_udp_peer.clone();
        req_notif.spawn_thread(move |_req, notif| {
            let payload = serde_json::json!({
                "type": "rumble",
                "large": notif.large_motor,
                "small": notif.small_motor
            });
            let _ = tx_rumble.send(payload.to_string());

            if let (Some(sock), Some(peer)) = (udp_sock_rumble.as_ref(), *udp_peer_rumble.lock().unwrap()) {
                let pkt = [b'R', notif.large_motor, notif.small_motor];
                let _ = sock.try_send_to(&pkt, peer);
            }
        });
    }

    let state = Arc::new(AppState {
        gamepad: Mutex::new(target),
        held_keys: Mutex::new(HeldKeys::new()),
        rv_active: AtomicBool::new(false),
        space_hb_active: AtomicBool::new(false),
        rv_state: Mutex::new(RvLiveState::default()),
        last_gp_sig: Mutex::new(None),
        tx_events: tx_events.clone(),
        stats: stats.clone(),
    });

    // 2. 60Hz RV Auto-Camera Follow loop
    let state_rv = state.clone();
    tokio::spawn(async move {
        let mut tick = tokio::time::interval(Duration::from_micros(16_667));
        loop {
            tick.tick().await;
            let rv = state_rv.rv_state.lock().unwrap().clone();
            if rv.mode == 2 && !rv.clutch_active && rv.steer.abs() > 0.05 && rv.cam_follow_speed > 0.0 {
                let drive = rv.gas.max(rv.brake * 0.6).max(0.25);
                let dx = (rv.steer * drive * rv.cam_follow_speed).round() as i32;
                if dx != 0 {
                    move_mouse_rel(dx, 0);
                }
            }
        }
    });

    // 3. GTA V Story Mode UDP Telemetry Listener (127.0.0.1:20777)
    let tx_telem = tx_events.clone();
    let udp_sock_telem = udp_ctrl_sock.clone();
    let udp_peer_telem = last_udp_peer.clone();
    let stats_telem = stats.clone();
    tokio::spawn(async move {
        if let Ok(sock) = UdpSocket::bind(("127.0.0.1", GTAV_TELEM_PORT)).await {
            let mut buf = [0u8; 1024];
            let mut last_push = Instant::now();
            while let Ok((len, _)) = sock.recv_from(&mut buf).await {
                if last_push.elapsed() < Duration::from_millis(25) {
                    continue;
                }
                last_push = Instant::now();
                if let Ok(text) = std::str::from_utf8(&buf[..len]) {
                    if let Ok(mut val) = serde_json::from_str::<serde_json::Value>(text) {
                        val["type"] = serde_json::Value::String("telem".to_string());
                        let _ = tx_telem.send(val.to_string());

                        let in_car = val.get("in_car").and_then(|v| v.as_u64()).unwrap_or(0) as u8;
                        let gear = val.get("gear").and_then(|v| v.as_u64()).unwrap_or(1) as u8;
                        let rpm_f = val.get("rpm").and_then(|v| v.as_f64()).unwrap_or(0.0) as f32;
                        let rpm = (rpm_f * 255.0).round().clamp(0.0, 255.0) as u8;
                        let slip = (val.get("slip").and_then(|v| v.as_f64()).unwrap_or(0.0) * 255.0).round().clamp(0.0, 255.0) as u8;
                        let slip_dir = (val.get("slip_dir").and_then(|v| v.as_f64()).unwrap_or(0.0) * 127.0).round().clamp(-127.0, 127.0) as i8;
                        let spd = val.get("spd").and_then(|v| v.as_f64()).unwrap_or(0.0).round().clamp(0.0, 65535.0) as u16;
                        {
                            let mut s = stats_telem.lock().unwrap();
                            s.gtav_active = true;
                            s.last_gtav_pkt = Some(Instant::now());
                            s.gtav_speed_kmh = spd;
                            s.gtav_gear = gear;
                            s.gtav_rpm = rpm_f.clamp(0.0, 1.0);
                        }

                        if let (Some(usock), Some(peer)) = (udp_sock_telem.as_ref(), *udp_peer_telem.lock().unwrap()) {
                            let spd_bytes = spd.to_le_bytes();
                            let tpkt = [b'T', in_car, gear, rpm, slip, slip_dir as u8, spd_bytes[0], spd_bytes[1]];
                            let _ = usock.try_send_to(&tpkt, peer);
                        }
                    }
                }
            }
        }
    });

    // 4. Raw 16-Byte UDP Controller Listener (0.0.0.0:9001) for native mobile clients
    if let Some(sock) = udp_ctrl_sock {
        let state_udp = state.clone();
        let peer_store = last_udp_peer.clone();
        let stats_udp = stats.clone();
        tokio::spawn(async move {
            let mut buf = [0u8; 256];
            let mut last_peer: Option<SocketAddr> = None;
            while let Ok((len, peer)) = sock.recv_from(&mut buf).await {
                if len == 4 && &buf[..4] == b"PING" {
                    let _ = sock.send_to(b"PONG", peer).await;
                    stats_udp.lock().unwrap().last_udp_pkt = Some(Instant::now());
                    continue;
                }
                if last_peer != Some(peer) {
                    last_peer = Some(peer);
                    *peer_store.lock().unwrap() = Some(peer);
                    stats_udp.lock().unwrap().udp_peer = Some(peer.to_string());
                }
                if len == 16 {
                    let pkt: [u8; 16] = buf[..16].try_into().unwrap();
                    apply_binary_packet(&state_udp, &pkt);
                }
            }
        });
    }

    // 5. Axum HTTP + WebSocket Server with TCP_NODELAY
    let app = Router::new()
        .route("/", get(index_handler))
        .route("/manifest.json", get(manifest_handler))
        .route("/sw.js", get(sw_handler))
        .route("/ws", get(ws_handler))
        .with_state(state.clone());

    let addr = SocketAddr::from(([0, 0, 0, 0], HTTP_PORT));
    if let Ok(listener) = tokio::net::TcpListener::bind(addr).await {
        stats.lock().unwrap().http_bound = true;
        axum::serve(listener, app)
            .with_graceful_shutdown(async move {
                while !shutdown.load(Ordering::Relaxed) {
                    tokio::time::sleep(Duration::from_millis(120)).await;
                }
            })
            .await
            .ok();
    }
    reset_outputs(&state);
}

fn main() {
    // Boost Windows process priority so games never starve controller packet handling
    unsafe {
        use windows_sys::Win32::System::Threading::{
            GetCurrentProcess, SetPriorityClass, HIGH_PRIORITY_CLASS,
        };
        SetPriorityClass(GetCurrentProcess(), HIGH_PRIORITY_CLASS);
    }

    let stats = Arc::new(Mutex::new(LiveStats::default()));
    let shutdown = Arc::new(AtomicBool::new(false));

    let stats_bg = stats.clone();
    let shutdown_bg = shutdown.clone();
    std::thread::spawn(move || {
        if let Ok(rt) = tokio::runtime::Builder::new_multi_thread()
            .enable_all()
            .build()
        {
            rt.block_on(run_server(stats_bg, shutdown_bg));
        }
    });

    let (rgba, w, h) = make_app_icon_rgba();
    let icon = eframe::egui::IconData {
        rgba,
        width: w,
        height: h,
    };

    let options = eframe::NativeOptions {
        viewport: eframe::egui::ViewportBuilder::default()
            .with_title("ApexDrive Server")
            .with_inner_size([540.0, 620.0])
            .with_min_inner_size([460.0, 520.0])
            .with_icon(icon),
        ..Default::default()
    };

    let stats_ui = stats.clone();
    let shutdown_ui = shutdown.clone();
    let _ = eframe::run_native(
        "ApexDrive Server",
        options,
        Box::new(move |cc| {
            Ok(Box::new(ServerGuiApp::new(
                cc.egui_ctx.clone(),
                stats_ui,
                shutdown_ui,
                HTTP_PORT,
                UDP_CTRL_PORT,
                GTAV_TELEM_PORT,
            )))
        }),
    );

    shutdown.store(true, Ordering::Relaxed);
}
