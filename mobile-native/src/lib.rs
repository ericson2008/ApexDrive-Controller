use eframe::egui;
use std::collections::HashMap;
use std::net::{SocketAddr, UdpSocket};
use std::sync::atomic::{AtomicBool, AtomicI32, AtomicU32, AtomicU64, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::time::{Duration, Instant};

#[derive(Clone, Copy, PartialEq, Eq)]
enum DriveMode {
    Wheel = 0,
    Ps5 = 1,
    Rv = 2,
    Plane = 3,
    Heli = 4,
    Fish = 5,
    Fernbus = 6,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum FernbusTab {
    CabDrive,
    DoorsCam,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum SteerTouchMode {
    Slide,
    Rotary,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum ConsoleProfile {
    Gta,
    Sim,
}

const GEARS: [&str; 8] = ["R", "N", "1", "2", "3", "4", "5", "6"];

// ============================================================================
// NATIVE ANDROID 200HZ QUATERNION SENSOR FUSION + 1-EURO FILTER
// ============================================================================
#[cfg(target_os = "android")]
fn quat_mul(a: [f32; 4], b: [f32; 4]) -> [f32; 4] {
    [
        a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1],
        a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
        a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3],
        a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2],
    ]
}

#[cfg(target_os = "android")]
fn quat_norm(q: [f32; 4]) -> [f32; 4] {
    let n = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt();
    if n > 1e-6 {
        [q[0] / n, q[1] / n, q[2] / n, q[3] / n]
    } else {
        [0.0, 0.0, 0.0, 1.0]
    }
}

#[cfg(target_os = "android")]
fn one_euro_step(
    val: f32,
    dt: f32,
    min_cutoff: f32,
    beta: f32,
    prev_raw: &mut f32,
    dx_filt: &mut f32,
    x_filt: &mut f32,
    init: &mut bool,
) -> f32 {
    if !*init {
        *init = true;
        *prev_raw = val;
        *dx_filt = 0.0;
        *x_filt = val;
        return val;
    }
    let two_pi = std::f32::consts::TAU;
    let dx = (val - *prev_raw) / dt;
    *prev_raw = val;
    let d_alpha = 1.0 / (1.0 + 1.0 / (two_pi * 1.0 * dt));
    *dx_filt += d_alpha * (dx - *dx_filt);
    let cutoff = min_cutoff + beta * dx_filt.abs();
    let alpha = 1.0 / (1.0 + 1.0 / (two_pi * cutoff * dt));
    *x_filt += alpha * (val - *x_filt);
    *x_filt
}

#[cfg(target_os = "android")]
fn start_android_tilt_sensor(
    raw_tilt_centideg: Arc<AtomicI32>,
    raw_pitch_centideg: Arc<AtomicI32>,
    recenter_req: Arc<AtomicBool>,
    smooth_pct: Arc<AtomicI32>,
) {
    std::thread::spawn(move || unsafe {
        let looper = ndk_sys::ALooper_prepare(ndk_sys::ALOOPER_PREPARE_ALLOW_NON_CALLBACKS as i32);
        let mgr = ndk_sys::ASensorManager_getInstance();
        if mgr.is_null() {
            return;
        }
        // Prefer hardware-fused Gyro+Accel Game Rotation Vector -> Rotation Vector -> Accel
        let game_rot = ndk_sys::ASensorManager_getDefaultSensor(
            mgr,
            ndk_sys::ASENSOR_TYPE_GAME_ROTATION_VECTOR as i32,
        );
        let rot_vec = if game_rot.is_null() {
            ndk_sys::ASensorManager_getDefaultSensor(
                mgr,
                ndk_sys::ASENSOR_TYPE_ROTATION_VECTOR as i32,
            )
        } else {
            game_rot
        };
        let (sensor, use_quat) = if !rot_vec.is_null() {
            (rot_vec, true)
        } else {
            let accel = ndk_sys::ASensorManager_getDefaultSensor(
                mgr,
                ndk_sys::ASENSOR_TYPE_ACCELEROMETER as i32,
            );
            if accel.is_null() {
                return;
            }
            (accel, false)
        };
        let queue = ndk_sys::ASensorManager_createEventQueue(mgr, looper, 1, None, std::ptr::null_mut());
        if queue.is_null() {
            return;
        }
        ndk_sys::ASensorEventQueue_enableSensor(queue, sensor);
        ndk_sys::ASensorEventQueue_setEventRate(queue, sensor, 5_000); // 200Hz

        let mut events: [ndk_sys::ASensorEvent; 8] = std::mem::zeroed();
        let mut q_ref = [0.0_f32, 0.0, 0.0, 1.0];
        let mut has_ref = false;
        let mut fb_roll_zero = 0.0_f32;
        let mut fb_pitch_zero = 0.0_f32;
        let mut prev_t = Instant::now();

        let (mut pr_r, mut dx_r, mut f_r, mut init_r) = (0.0_f32, 0.0, 0.0, false);
        let (mut pr_p, mut dx_p, mut f_p, mut init_p) = (0.0_f32, 0.0, 0.0, false);

        loop {
            let count = ndk_sys::ASensorEventQueue_getEvents(queue, events.as_mut_ptr(), 8);
            if count > 0 {
                let ev = &events[(count - 1) as usize];
                let (mut raw_roll, mut raw_pitch) = if use_quat {
                    let d = ev.__bindgen_anon_1.__bindgen_anon_1.data;
                    let mut w = d[3];
                    if w == 0.0 {
                        w = (1.0 - (d[0] * d[0] + d[1] * d[1] + d[2] * d[2])).max(0.0).sqrt();
                    }
                    let q_cur = quat_norm([d[0], d[1], d[2], w]);
                    if !has_ref || recenter_req.swap(false, Ordering::Relaxed) {
                        q_ref = q_cur;
                        has_ref = true;
                        init_r = false;
                        init_p = false;
                    }
                    let q_conj = [-q_ref[0], -q_ref[1], -q_ref[2], q_ref[3]];
                    let mut q_rel = quat_mul(q_conj, q_cur);
                    if q_rel[3] < 0.0 {
                        q_rel = [-q_rel[0], -q_rel[1], -q_rel[2], -q_rel[3]];
                    }
                    let r = -2.0 * q_rel[2].atan2(q_rel[3]).to_degrees();
                    let p = 2.0 * q_rel[1].atan2(q_rel[3]).to_degrees();
                    (r, p)
                } else {
                    let vec = ev.__bindgen_anon_1.__bindgen_anon_1.acceleration;
                    let x = vec.__bindgen_anon_1.__bindgen_anon_1.x;
                    let y = vec.__bindgen_anon_1.__bindgen_anon_1.y;
                    let z = vec.__bindgen_anon_1.__bindgen_anon_1.z;
                    let abs_r = y.atan2(x).to_degrees();
                    let abs_p = z.atan2((x * x + y * y).sqrt()).to_degrees();
                    if !has_ref || recenter_req.swap(false, Ordering::Relaxed) {
                        fb_roll_zero = abs_r;
                        fb_pitch_zero = abs_p;
                        has_ref = true;
                        init_r = false;
                        init_p = false;
                    }
                    let mut dr = abs_r - fb_roll_zero;
                    if dr > 180.0 { dr -= 360.0; }
                    if dr < -180.0 { dr += 360.0; }
                    (dr, abs_p - fb_pitch_zero)
                };

                let now = Instant::now();
                let dt = now.duration_since(prev_t).as_secs_f32().clamp(0.001, 0.05);
                prev_t = now;
                let sl = (smooth_pct.load(Ordering::Relaxed) as f32 / 100.0).clamp(0.05, 0.95);
                let min_cutoff = (3.8 - sl * 3.0).clamp(0.6, 4.0);
                let beta = 0.075;

                raw_roll = one_euro_step(raw_roll, dt, min_cutoff, beta, &mut pr_r, &mut dx_r, &mut f_r, &mut init_r);
                raw_pitch = one_euro_step(raw_pitch, dt, min_cutoff, beta, &mut pr_p, &mut dx_p, &mut f_p, &mut init_p);

                raw_tilt_centideg.store((raw_roll * 100.0).round() as i32, Ordering::Relaxed);
                raw_pitch_centideg.store((raw_pitch * 100.0).round() as i32, Ordering::Relaxed);
            }
            std::thread::sleep(std::time::Duration::from_millis(2));
        }
    });
}

#[cfg(not(target_os = "android"))]
fn start_android_tilt_sensor(
    _raw_tilt_centideg: Arc<AtomicI32>,
    _raw_pitch_centideg: Arc<AtomicI32>,
    _recenter_req: Arc<AtomicBool>,
    _smooth_pct: Arc<AtomicI32>,
) {}

#[cfg(target_os = "android")]
fn start_android_vibrator() -> std::sync::mpsc::SyncSender<i64> {
    let (tx, rx) = std::sync::mpsc::sync_channel::<i64>(2);
    std::thread::spawn(move || {
        let ctx = ndk_context::android_context();
        let vm = unsafe { jni::JavaVM::from_raw(ctx.vm().cast()) };
        while let Ok(ms) = rx.recv() {
            if ms <= 0 {
                continue;
            }
            let _ = vm.attach_current_thread(|env| -> jni::errors::Result<()> {
                let activity = unsafe { jni::objects::JObject::from_raw(env, ctx.context().cast()) };
                let svc_name = env.new_string("vibrator")?;
                let vibrator = env
                    .call_method(
                        &activity,
                        jni::jni_str!("getSystemService"),
                        jni::jni_sig!("(Ljava/lang/String;)Ljava/lang/Object;"),
                        &[jni::objects::JValue::Object(&svc_name)],
                    )?
                    .l()?;
                if !vibrator.is_null() {
                    let _ = env.call_method(
                        &vibrator,
                        jni::jni_str!("vibrate"),
                        jni::jni_sig!("(J)V"),
                        &[jni::objects::JValue::Long(ms)],
                    );
                }
                std::mem::forget(activity);
                Ok(())
            });
        }
    });
    tx
}

#[cfg(not(target_os = "android"))]
fn start_android_vibrator() -> std::sync::mpsc::SyncSender<i64> {
    let (tx, _rx) = std::sync::mpsc::sync_channel::<i64>(1);
    tx
}

#[cfg(target_os = "android")]
fn acquire_android_low_latency_wifi_lock() {
    std::thread::spawn(|| {
        let ctx = ndk_context::android_context();
        let vm = unsafe { jni::JavaVM::from_raw(ctx.vm().cast()) };
        let _ = vm.attach_current_thread(|env| -> jni::errors::Result<()> {
            let activity = unsafe { jni::objects::JObject::from_raw(env, ctx.context().cast()) };
            let app_ctx = env
                .call_method(
                    &activity,
                    jni::jni_str!("getApplicationContext"),
                    jni::jni_sig!("()Landroid/content/Context;"),
                    &[],
                )?
                .l()?;
            let svc_name = env.new_string("wifi")?;
            let wifi_mgr = env
                .call_method(
                    &app_ctx,
                    jni::jni_str!("getSystemService"),
                    jni::jni_sig!("(Ljava/lang/String;)Ljava/lang/Object;"),
                    &[jni::objects::JValue::Object(&svc_name)],
                )?
                .l()?;
            if !wifi_mgr.is_null() {
                let tag = env.new_string("ApexDriveLowLatency")?;
                // 4 = WIFI_MODE_FULL_LOW_LATENCY (Android 10+), fallback 3 = WIFI_MODE_FULL_HIGH_PERF
                let lock = env
                    .call_method(
                        &wifi_mgr,
                        jni::jni_str!("createWifiLock"),
                        jni::jni_sig!("(ILjava/lang/String;)Landroid/net/wifi/WifiManager$WifiLock;"),
                        &[jni::objects::JValue::Int(4), jni::objects::JValue::Object(&tag)],
                    )
                    .or_else(|_| {
                        env.call_method(
                            &wifi_mgr,
                            jni::jni_str!("createWifiLock"),
                            jni::jni_sig!("(ILjava/lang/String;)Landroid/net/wifi/WifiManager$WifiLock;"),
                            &[jni::objects::JValue::Int(3), jni::objects::JValue::Object(&tag)],
                        )
                    })?
                    .l()?;
                if !lock.is_null() {
                    let _ = env.call_method(
                        &lock,
                        jni::jni_str!("setReferenceCounted"),
                        jni::jni_sig!("(Z)V"),
                        &[jni::objects::JValue::Bool(false)],
                    );
                    let _ = env.call_method(
                        &lock,
                        jni::jni_str!("acquire"),
                        jni::jni_sig!("()V"),
                        &[],
                    );
                    // Keep GlobalRef alive for app lifetime
                    if let Ok(gref) = env.new_global_ref(&lock) {
                        std::mem::forget(gref);
                    }
                }
            }
            std::mem::forget(activity);
            Ok(())
        });
    });
}

#[cfg(not(target_os = "android"))]
fn acquire_android_low_latency_wifi_lock() {}

#[cfg(target_os = "android")]
fn set_socket_low_latency_tos(sock: &UdpSocket) {
    use std::os::unix::io::AsRawFd;
    extern "C" {
        fn setsockopt(
            socket: i32,
            level: i32,
            option_name: i32,
            option_value: *const std::ffi::c_void,
            option_len: u32,
        ) -> i32;
    }
    let tos: i32 = 0xB8; // DSCP EF (Expedited Forwarding) -> WMM AC_VO
    unsafe {
        setsockopt(
            sock.as_raw_fd(),
            0, // IPPROTO_IP
            1, // IP_TOS
            (&tos as *const i32).cast(),
            std::mem::size_of::<i32>() as u32,
        );
    }
}

#[cfg(not(target_os = "android"))]
fn set_socket_low_latency_tos(_sock: &UdpSocket) {}

struct NetEngine {
    start_time: Instant,
    connected: AtomicBool,
    target: Mutex<Option<SocketAddr>>,
    pkt: Mutex<[u8; 16]>,
    wake_mu: Mutex<u64>,
    wake_cv: Condvar,
    ping_sent_us: AtomicU64,
    ping_ms: AtomicI32,
    last_pong_ms: AtomicU64,
    packets_sent: AtomicU64,
    telem_in_car: AtomicBool,
    telem_gear: AtomicU32,
    telem_rpm_byte: AtomicU32,
    telem_slip_byte: AtomicU32,
    telem_slip_dir_i8: AtomicI32,
    telem_speed_kmh: AtomicU32,
    telem_at_ms: AtomicU64,
}

impl NetEngine {
    fn start(vib_tx: std::sync::mpsc::SyncSender<i64>) -> Arc<Self> {
        let engine = Arc::new(Self {
            start_time: Instant::now(),
            connected: AtomicBool::new(false),
            target: Mutex::new(None),
            pkt: Mutex::new([0u8; 16]),
            wake_mu: Mutex::new(0),
            wake_cv: Condvar::new(),
            ping_sent_us: AtomicU64::new(0),
            ping_ms: AtomicI32::new(-1),
            last_pong_ms: AtomicU64::new(0),
            packets_sent: AtomicU64::new(0),
            telem_in_car: AtomicBool::new(false),
            telem_gear: AtomicU32::new(1),
            telem_rpm_byte: AtomicU32::new(0),
            telem_slip_byte: AtomicU32::new(0),
            telem_slip_dir_i8: AtomicI32::new(0),
            telem_speed_kmh: AtomicU32::new(0),
            telem_at_ms: AtomicU64::new(0),
        });

        let sock = UdpSocket::bind("0.0.0.0:0").ok();
        if let Some(ref s) = sock {
            set_socket_low_latency_tos(s);
        }

        if let Some(tx_sock) = sock {
            if let Ok(rx_sock) = tx_sock.try_clone() {
                let eng_rx = engine.clone();
                std::thread::spawn(move || {
                    let mut buf = [0u8; 32];
                    let mut last_rumble = Instant::now();
                    while let Ok((len, _)) = rx_sock.recv_from(&mut buf) {
                        let now_ms = eng_rx.start_time.elapsed().as_millis() as u64;
                        if len >= 4 && &buf[..4] == b"PONG" {
                            let now_us = eng_rx.start_time.elapsed().as_micros() as u64;
                            let sent_us = eng_rx.ping_sent_us.load(Ordering::Relaxed);
                            if sent_us > 0 && now_us >= sent_us {
                                let rtt_ms = ((now_us - sent_us) as f32 / 1000.0).round().max(1.0) as i32;
                                eng_rx.ping_ms.store(rtt_ms, Ordering::Relaxed);
                            }
                            eng_rx.last_pong_ms.store(now_ms, Ordering::Relaxed);
                        } else if len >= 3 && buf[0] == b'R' {
                            let large = buf[1] as f32;
                            let small = buf[2] as f32;
                            if (large > 30.0 || small > 45.0) && last_rumble.elapsed().as_millis() > 65 {
                                last_rumble = Instant::now();
                                let ms = (20.0 + (large * 0.20 + small * 0.10)).round() as i64;
                                let _ = vib_tx.try_send(ms.clamp(18, 250));
                            }
                        } else if len >= 8 && buf[0] == b'T' {
                            eng_rx.telem_in_car.store(buf[1] != 0, Ordering::Relaxed);
                            eng_rx.telem_gear.store(buf[2] as u32, Ordering::Relaxed);
                            eng_rx.telem_rpm_byte.store(buf[3] as u32, Ordering::Relaxed);
                            eng_rx.telem_slip_byte.store(buf[4] as u32, Ordering::Relaxed);
                            eng_rx.telem_slip_dir_i8.store((buf[5] as i8) as i32, Ordering::Relaxed);
                            eng_rx.telem_speed_kmh.store(u16::from_le_bytes([buf[6], buf[7]]) as u32, Ordering::Relaxed);
                            eng_rx.telem_at_ms.store(now_ms, Ordering::Relaxed);
                        }
                    }
                });
            }

            let eng_tx = engine.clone();
            std::thread::spawn(move || {
                let mut last_seq = 0u64;
                let mut last_keepalive = Instant::now();
                let mut last_ping = Instant::now() - Duration::from_secs(1);
                loop {
                    let seq = {
                        let g = eng_tx.wake_mu.lock().unwrap();
                        let (g, _) = eng_tx
                            .wake_cv
                            .wait_timeout(g, Duration::from_millis(12))
                            .unwrap();
                        *g
                    };
                    if !eng_tx.connected.load(Ordering::Relaxed) {
                        last_seq = seq;
                        continue;
                    }
                    let target = *eng_tx.target.lock().unwrap();
                    let Some(target) = target else { continue; };

                    let pkt_changed = seq != last_seq;
                    if pkt_changed || last_keepalive.elapsed().as_millis() >= 12 {
                        let pkt = *eng_tx.pkt.lock().unwrap();
                        if tx_sock.send_to(&pkt, target).is_ok() {
                            last_seq = seq;
                            last_keepalive = Instant::now();
                            eng_tx.packets_sent.fetch_add(1, Ordering::Relaxed);
                        }
                    }

                    if last_ping.elapsed().as_millis() >= 250 {
                        let now_us = eng_tx.start_time.elapsed().as_micros() as u64;
                        eng_tx.ping_sent_us.store(now_us, Ordering::Relaxed);
                        if tx_sock.send_to(b"PING", target).is_ok() {
                            last_ping = Instant::now();
                        }
                    }
                }
            });
        }

        engine
    }

    fn wake(&self) {
        let mut g = self.wake_mu.lock().unwrap();
        *g = g.wrapping_add(1);
        self.wake_cv.notify_one();
    }
}

fn apply_modern_theme(ctx: &egui::Context) {
    let mut style = (*ctx.style()).clone();
    style.spacing.item_spacing = egui::vec2(6.0, 6.0);
    style.spacing.button_padding = egui::vec2(9.0, 5.0);

    let mut v = egui::Visuals::dark();
    v.panel_fill = egui::Color32::from_rgb(7, 10, 16);
    v.window_fill = egui::Color32::from_rgb(10, 15, 24);
    v.extreme_bg_color = egui::Color32::from_rgb(5, 7, 11);
    v.faint_bg_color = egui::Color32::from_rgb(15, 22, 34);

    let r = egui::Rounding::same(8.0);
    v.widgets.noninteractive.rounding = r;
    v.widgets.noninteractive.bg_fill = egui::Color32::from_rgb(13, 18, 28);
    v.widgets.noninteractive.bg_stroke = egui::Stroke::new(1.0_f32, egui::Color32::from_rgba_unmultiplied(255, 255, 255, 20));

    v.widgets.inactive.rounding = r;
    v.widgets.inactive.bg_fill = egui::Color32::from_rgb(20, 28, 43);
    v.widgets.inactive.bg_stroke = egui::Stroke::new(1.0_f32, egui::Color32::from_rgb(42, 56, 82));
    v.widgets.inactive.fg_stroke = egui::Stroke::new(1.0_f32, egui::Color32::from_rgb(226, 232, 240));

    v.widgets.hovered.rounding = r;
    v.widgets.hovered.bg_fill = egui::Color32::from_rgb(28, 39, 59);
    v.widgets.hovered.bg_stroke = egui::Stroke::new(1.0_f32, egui::Color32::from_rgb(56, 189, 248));

    v.widgets.active.rounding = r;
    v.widgets.active.bg_fill = egui::Color32::from_rgb(2, 132, 199);
    v.widgets.active.bg_stroke = egui::Stroke::new(1.5_f32, egui::Color32::from_rgb(125, 211, 252));
    v.widgets.active.fg_stroke = egui::Stroke::new(1.5_f32, egui::Color32::WHITE);

    v.selection.bg_fill = egui::Color32::from_rgb(2, 132, 199);
    v.selection.stroke = egui::Stroke::new(1.5_f32, egui::Color32::from_rgb(56, 189, 248));

    style.visuals = v;
    ctx.set_style(style);
}

pub struct ApexMobileApp {
    server_ip: String,
    udp_port: u16,
    net: Arc<NetEngine>,
    connected: bool,

    mode: DriveMode,
    steer_touch_mode: SteerTouchMode,
    console_profile: ConsoleProfile,
    show_game_picker: bool,
    show_tune: bool,
    ui_locked: bool,

    tilt_enabled: bool,
    tilt_invert: bool,
    pitch_invert: bool,
    overturn_react: bool,
    speed_steer: bool,
    drift_assist: bool,

    wheel_scale: f32,
    max_steer_deg: f32,
    steer_sens: f32,
    deadzone_boost: f32,
    steer_expo: f32,
    tilt_max_angle: f32,
    tilt_smoothing: f32,
    tilt_deadzone: f32,
    #[allow(dead_code)]
    cam_follow_speed: f32,
    haptic_scale: f32,
    gas_cap: f32,

    cruise_active: bool,
    cruise_gas: f32,
    gear_idx: usize,
    prev_lb: bool,
    prev_rb: bool,

    tilt_zero_deg: f32,
    raw_tilt_centideg: Arc<AtomicI32>,
    pitch_zero_deg: f32,
    raw_pitch_centideg: Arc<AtomicI32>,
    tilt_recenter: Arc<AtomicBool>,
    tilt_smooth_pct: Arc<AtomicI32>,
    fernbus_tab: FernbusTab,
    fb_mask: u32,
    prev_fb_mask: u32,

    wheel_angle: f32,
    slide_pointer_id: Option<u64>,
    slide_anchor_pos: Option<egui::Pos2>,
    slide_thumb_pos: Option<egui::Pos2>,
    rotary_prev_angle: f32,

    ls_pointer_id: Option<u64>,
    rs_pointer_id: Option<u64>,
    brake_pointer_id: Option<u64>,
    gas_pointer_id: Option<u64>,

    gas: f32,
    brake: f32,
    lx: f32,
    ly: f32,
    rx: f32,
    ry: f32,
    buttons_mask: u16,

    active_touches: HashMap<u64, egui::Pos2>,
    has_real_touch: bool,
    last_pong_recv: Option<Instant>,
    ping_ms: Option<u32>,
    packets_sent: u64,
    prev_buttons_mask: u16,
    last_sent_pkt: [u8; 16],
    cached_target: Option<std::net::SocketAddr>,
    gtav_in_car: bool,
    gtav_speed_kmh: u16,
    gtav_gear: u8,
    gtav_rpm: f32,
    gtav_slip: f32,
    gtav_slip_dir: f32,
    last_active_steer_sign: f32,
    drift_assist_active: bool,
    last_gtav_telem: Option<Instant>,
    theme_applied: bool,
    vib_tx: std::sync::mpsc::SyncSender<i64>,
}

impl Default for ApexMobileApp {
    fn default() -> Self {
        acquire_android_low_latency_wifi_lock();
        let vib_tx = start_android_vibrator();
        let net = NetEngine::start(vib_tx.clone());
        let raw_tilt = Arc::new(AtomicI32::new(0));
        let raw_pitch = Arc::new(AtomicI32::new(0));
        let tilt_recenter = Arc::new(AtomicBool::new(true));
        let tilt_smooth_pct = Arc::new(AtomicI32::new(25));
        start_android_tilt_sensor(
            raw_tilt.clone(),
            raw_pitch.clone(),
            tilt_recenter.clone(),
            tilt_smooth_pct.clone(),
        );

        Self {
            server_ip: "192.168.1.50".to_string(),
            udp_port: 9001,
            net,
            connected: false,
            mode: DriveMode::Wheel,
            steer_touch_mode: SteerTouchMode::Slide,
            console_profile: ConsoleProfile::Gta,
            show_game_picker: true,
            show_tune: false,
            ui_locked: false,
            tilt_enabled: false,
            tilt_invert: false,
            pitch_invert: false,
            overturn_react: false,
            speed_steer: true,
            drift_assist: true,
            wheel_scale: 1.0,
            max_steer_deg: 90.0,
            steer_sens: 1.0,
            deadzone_boost: 0.0,
            steer_expo: 1.0,
            tilt_max_angle: 28.0,
            tilt_smoothing: 0.25,
            tilt_deadzone: 0.0,
            cam_follow_speed: 10.0,
            haptic_scale: 1.0,
            gas_cap: 1.0,
            cruise_active: false,
            cruise_gas: 0.0,
            gear_idx: 2, // '1'
            prev_lb: false,
            prev_rb: false,
            tilt_zero_deg: 0.0,
            raw_tilt_centideg: raw_tilt,
            pitch_zero_deg: 0.0,
            raw_pitch_centideg: raw_pitch,
            tilt_recenter,
            tilt_smooth_pct,
            fernbus_tab: FernbusTab::CabDrive,
            fb_mask: 0,
            prev_fb_mask: 0,
            wheel_angle: 0.0,
            slide_pointer_id: None,
            slide_anchor_pos: None,
            slide_thumb_pos: None,
            rotary_prev_angle: 0.0,
            ls_pointer_id: None,
            rs_pointer_id: None,
            brake_pointer_id: None,
            gas_pointer_id: None,
            gas: 0.0,
            brake: 0.0,
            lx: 0.0,
            ly: 0.0,
            rx: 0.0,
            ry: 0.0,
            buttons_mask: 0,
            active_touches: HashMap::new(),
            has_real_touch: false,
            last_pong_recv: None,
            ping_ms: None,
            packets_sent: 0,
            prev_buttons_mask: 0,
            last_sent_pkt: [0u8; 16],
            cached_target: None,
            gtav_in_car: false,
            gtav_speed_kmh: 0,
            gtav_gear: 1,
            gtav_rpm: 0.0,
            gtav_slip: 0.0,
            gtav_slip_dir: 0.0,
            last_active_steer_sign: 0.0,
            drift_assist_active: false,
            last_gtav_telem: None,
            theme_applied: false,
            vib_tx,
        }
    }
}

impl ApexMobileApp {
    fn update_touches(&mut self, ctx: &egui::Context) {
        const MOUSE_FALLBACK_ID: u64 = u64::MAX;
        ctx.input(|i| {
            for ev in &i.events {
                if let egui::Event::Touch { id, phase, pos, .. } = ev {
                    self.has_real_touch = true;
                    match phase {
                        egui::TouchPhase::Start | egui::TouchPhase::Move => {
                            self.active_touches.insert(id.0, *pos);
                        }
                        egui::TouchPhase::End | egui::TouchPhase::Cancel => {
                            self.active_touches.remove(&id.0);
                        }
                    }
                }
            }
            // Only use mouse fallback on desktop (when no real touchscreen events have occurred)
            if !self.has_real_touch {
                if i.pointer.any_down() {
                    if let Some(pos) = i.pointer.interact_pos() {
                        self.active_touches.insert(MOUSE_FALLBACK_ID, pos);
                    }
                } else {
                    self.active_touches.remove(&MOUSE_FALLBACK_ID);
                }
            }
        });
    }

    fn apply_overturn(&self, unclamped: f32) -> f32 {
        let abs_v = unclamped.abs();
        if !self.overturn_react || abs_v <= 1.0 {
            return unclamped.clamp(-1.0, 1.0);
        }
        let reacted = 1.0 - (abs_v - 1.0) * 2.0;
        unclamped.signum() * reacted.clamp(-1.0, 1.0)
    }

    fn compute_steer_output(&self, raw_norm: f32) -> f32 {
        if raw_norm.abs() < 0.004 {
            return 0.0;
        }
        let sign = raw_norm.signum();
        let speed_damp = if self.speed_steer {
            let gas_over = (self.gas - 0.35).max(0.0) / 0.65;
            // Fade speed damping out as you approach full lock so you ALWAYS reach 100% turn
            let lock_fade = (1.0 - ((raw_norm.abs() - 0.65).max(0.0) / 0.35)).clamp(0.0, 1.0);
            1.0 - gas_over * 0.30 * lock_fade
        } else {
            1.0
        };
        let mag = (raw_norm.abs() * self.steer_sens * speed_damp).min(1.0);
        let curved = mag.powf(self.steer_expo);
        // Smoothly ramp any deadzone_boost from 0 -> 12% input so steering never jumps at 1 degree
        let ramp = (mag / 0.12).min(1.0);
        let boost = self.deadzone_boost * ramp;
        let boosted = boost + (1.0 - boost) * curved;
        (sign * boosted.min(1.0)).clamp(-1.0, 1.0)
    }

    fn refresh_target_addr(&mut self) {
        let ip = self.server_ip.trim();
        let addr_str = if ip.contains(':') {
            ip.to_string()
        } else {
            format!("{}:{}", ip, self.udp_port)
        };
        self.cached_target = addr_str.parse().ok();
        *self.net.target.lock().unwrap() = self.cached_target;
    }

    fn trigger_haptic(&self, ms: i64) {
        if self.haptic_scale <= 0.0 {
            return;
        }
        let scaled = ((ms as f32) * self.haptic_scale).round().clamp(18.0, 250.0) as i64;
        let _ = self.vib_tx.try_send(scaled);
    }

    fn poll_udp_pong(&mut self) {
        if self.connected && self.cached_target.is_none() {
            self.refresh_target_addr();
        }
        self.net.connected.store(self.connected, Ordering::Relaxed);
        let p = self.net.ping_ms.load(Ordering::Relaxed);
        if p >= 0 {
            self.ping_ms = Some(p as u32);
        }
        let now_ms = self.net.start_time.elapsed().as_millis() as u64;
        let pong_ms = self.net.last_pong_ms.load(Ordering::Relaxed);
        if pong_ms > 0 && now_ms.saturating_sub(pong_ms) < 3500 {
            self.last_pong_recv = Some(Instant::now());
        } else if !self.connected {
            self.last_pong_recv = None;
        }
        self.packets_sent = self.net.packets_sent.load(Ordering::Relaxed);

        let telem_ms = self.net.telem_at_ms.load(Ordering::Relaxed);
        if telem_ms > 0 && now_ms.saturating_sub(telem_ms) < 1500 {
            self.gtav_in_car = self.net.telem_in_car.load(Ordering::Relaxed);
            self.gtav_gear = self.net.telem_gear.load(Ordering::Relaxed) as u8;
            self.gtav_rpm = self.net.telem_rpm_byte.load(Ordering::Relaxed) as f32 / 255.0;
            self.gtav_slip = self.net.telem_slip_byte.load(Ordering::Relaxed) as f32 / 255.0;
            self.gtav_slip_dir = self.net.telem_slip_dir_i8.load(Ordering::Relaxed) as f32 / 127.0;
            self.gtav_speed_kmh = self.net.telem_speed_kmh.load(Ordering::Relaxed) as u16;
            self.last_gtav_telem = Some(Instant::now());
        }
    }

    fn send_udp_16b(&mut self) {
        self.net.connected.store(self.connected, Ordering::Relaxed);
        if !self.connected {
            return;
        }
        if self.cached_target.is_none() {
            self.refresh_target_addr();
        }
        if self.cached_target.is_none() {
            return;
        }
        let mut pkt = [0u8; 16];
        pkt[0] = match self.mode {
            DriveMode::Ps5 => 1,
            DriveMode::Rv => 2,
            DriveMode::Fernbus => 3,
            DriveMode::Wheel | DriveMode::Plane | DriveMode::Heli | DriveMode::Fish => 0,
        };
        pkt[1] = 0;
        let lx_i = (self.lx * 32767.0).round() as i16;
        let ly_i = (self.ly * 32767.0).round() as i16;
        let rx_i = (self.rx * 32767.0).round() as i16;
        let ry_i = (self.ry * 32767.0).round() as i16;
        let gas_u = (self.gas * 65535.0).round() as u16;
        let brk_u = (self.brake * 65535.0).round() as u16;

        pkt[2..4].copy_from_slice(&lx_i.to_le_bytes());
        if self.mode == DriveMode::Fernbus {
            let lo = (self.fb_mask & 0xFFFF) as u16;
            let hi = ((self.fb_mask >> 16) & 0xFFFF) as u16;
            pkt[4..6].copy_from_slice(&hi.to_le_bytes());
            pkt[6..8].copy_from_slice(&rx_i.to_le_bytes());
            pkt[8..10].copy_from_slice(&ry_i.to_le_bytes());
            pkt[10..12].copy_from_slice(&gas_u.to_le_bytes());
            pkt[12..14].copy_from_slice(&brk_u.to_le_bytes());
            pkt[14..16].copy_from_slice(&lo.to_le_bytes());
        } else {
            pkt[4..6].copy_from_slice(&ly_i.to_le_bytes());
            pkt[6..8].copy_from_slice(&rx_i.to_le_bytes());
            pkt[8..10].copy_from_slice(&ry_i.to_le_bytes());
            pkt[10..12].copy_from_slice(&gas_u.to_le_bytes());
            pkt[12..14].copy_from_slice(&brk_u.to_le_bytes());
            pkt[14..16].copy_from_slice(&self.buttons_mask.to_le_bytes());
        }

        // Wake dedicated UDP sender immediately whenever state changes
        if pkt != self.last_sent_pkt {
            *self.net.pkt.lock().unwrap() = pkt;
            self.last_sent_pkt = pkt;
            self.net.wake();
        }
    }

    fn draw_wheel(&self, ui: &mut egui::Ui, rect: egui::Rect) {
        let painter = ui.painter_at(rect);
        // Subtle Cockpit Card Container
        painter.rect_filled(rect, 14.0, egui::Color32::from_rgb(10, 14, 22));
        painter.rect_stroke(
            rect,
            14.0,
            egui::Stroke::new(
                1.0_f32,
                if self.tilt_enabled || self.slide_pointer_id.is_some() {
                    egui::Color32::from_rgba_unmultiplied(56, 189, 248, 80)
                } else {
                    egui::Color32::from_rgba_unmultiplied(255, 255, 255, 22)
                },
            ),
        );

        let center = rect.center();
        let radius = ((rect.width().min(rect.height()) * 0.36) * self.wheel_scale).clamp(32.0, rect.width().min(rect.height()) * 0.46);
        let angle_rad = self.wheel_angle.to_radians();

        // 7-LED Shift / Throttle Light Array at Top Center of Wheel Card
        let led_colors = [
            egui::Color32::from_rgb(16, 185, 129),
            egui::Color32::from_rgb(16, 185, 129),
            egui::Color32::from_rgb(56, 189, 248),
            egui::Color32::from_rgb(56, 189, 248),
            egui::Color32::from_rgb(245, 158, 11),
            egui::Color32::from_rgb(245, 158, 11),
            egui::Color32::from_rgb(244, 63, 94),
        ];
        let led_start_x = center.x - 42.0;
        let telem_active = self.last_gtav_telem.map(|t| t.elapsed().as_secs_f32() < 1.5).unwrap_or(false) && self.gtav_in_car;
        let rpm_val = if telem_active { self.gtav_rpm } else { self.gas };
        for (i, col) in led_colors.iter().enumerate() {
            let threshold = 0.15 + (i as f32) * 0.12;
            let lit = rpm_val >= threshold;
            let led_r = egui::Rect::from_min_size(
                egui::pos2(led_start_x + (i as f32) * 13.0, rect.top() + 8.0),
                egui::vec2(9.0, 5.0),
            );
            painter.rect_filled(
                led_r,
                2.0,
                if lit { *col } else { egui::Color32::from_rgba_unmultiplied(255, 255, 255, 22) },
            );
        }

        // Outer Telemetry Glow Ring + Degree Scale Ticks
        painter.circle_stroke(
            center,
            radius + 11.0_f32,
            egui::Stroke::new(2.0_f32, egui::Color32::from_rgba_unmultiplied(56, 189, 248, 50)),
        );
        for deg in [-90.0_f32, -45.0, 0.0, 45.0, 90.0] {
            let a = deg.to_radians();
            let dir = egui::vec2(a.sin(), -a.cos());
            let inner = if deg == 0.0 { radius + 12.0 } else { radius + 14.0 };
            let outer = radius + 19.0;
            let col = if deg == 0.0 {
                egui::Color32::from_rgb(56, 189, 248)
            } else {
                egui::Color32::from_rgba_unmultiplied(148, 163, 184, 110)
            };
            painter.line_segment([center + dir * inner, center + dir * outer], egui::Stroke::new(1.5_f32, col));
        }
        // Main Carbon Rim
        painter.circle_stroke(
            center,
            radius,
            egui::Stroke::new(16.0_f32, egui::Color32::from_rgb(27, 36, 54)),
        );
        // Alcantara side grip arcs
        painter.circle_stroke(
            center,
            radius,
            egui::Stroke::new(10.0_f32, egui::Color32::from_rgba_unmultiplied(8, 11, 18, 180)),
        );

        // Top Red Center Stripe
        let stripe_dir = egui::vec2(angle_rad.sin(), -angle_rad.cos());
        painter.line_segment(
            [center + stripe_dir * (radius - 8.0), center + stripe_dir * (radius + 8.0)],
            egui::Stroke::new(7.0_f32, egui::Color32::from_rgb(244, 63, 94)),
        );

        // 3 Brushed Metal Spokes: Left (-90°), Right (+90°), Down (180°)
        for offset in [std::f32::consts::FRAC_PI_2, -std::f32::consts::FRAC_PI_2, std::f32::consts::PI] {
            let a = angle_rad + offset;
            let d = egui::vec2(a.sin(), -a.cos());
            painter.line_segment(
                [center + d * 30.0, center + d * (radius - 7.0)],
                egui::Stroke::new(10.0_f32, egui::Color32::from_rgb(71, 85, 105)),
            );
        }

        // Alcantara Side Grips (Left & Right arcs)
        for side in [-1.0_f32, 1.0] {
            let mut grip_pts = Vec::with_capacity(13);
            for i in -6..=6 {
                let deg = (i as f32) * 6.0;
                let a = angle_rad + side * std::f32::consts::FRAC_PI_2 + deg.to_radians();
                grip_pts.push(center + egui::vec2(a.sin(), -a.cos()) * radius);
            }
            painter.add(egui::Shape::line(
                grip_pts,
                egui::Stroke::new(18.0_f32, egui::Color32::from_rgb(9, 13, 22)),
            ));
        }

        // Center Telemetry Hub
        painter.circle_filled(center, 34.0, egui::Color32::from_rgb(10, 15, 25));
        painter.circle_stroke(
            center,
            34.0,
            egui::Stroke::new(2.0_f32, egui::Color32::from_rgb(56, 189, 248)),
        );

        // Artificial Tilt Horizon line
        if self.tilt_enabled {
            let h_dir = egui::vec2((-angle_rad).cos(), (-angle_rad).sin());
            painter.line_segment(
                [center - h_dir * 22.0, center + h_dir * 22.0],
                egui::Stroke::new(1.5_f32, egui::Color32::from_rgba_unmultiplied(52, 211, 153, 130)),
            );
        }

        let telem_active = self.last_gtav_telem.map(|t| t.elapsed().as_secs_f32() < 1.5).unwrap_or(false) && self.gtav_in_car;
        let top_txt = if self.drift_assist_active {
            "AUTO DRIFT".to_string()
        } else if telem_active {
            format!("{} KM/H", self.gtav_speed_kmh)
        } else {
            "APEX GT".to_string()
        };
        let gear_txt = if telem_active {
            if self.gtav_gear == 0 { "GEAR: R".to_string() } else { format!("GEAR: {}", self.gtav_gear) }
        } else {
            format!("GEAR: {}", GEARS[self.gear_idx])
        };
        painter.text(
            center - egui::vec2(0.0, 12.0),
            egui::Align2::CENTER_CENTER,
            top_txt,
            egui::FontId::proportional(8.5),
            if telem_active && self.gtav_slip > 0.25 { egui::Color32::from_rgb(245, 158, 11) } else { egui::Color32::from_rgb(56, 189, 248) },
        );
        painter.text(
            center + egui::vec2(0.0, 1.0),
            egui::Align2::CENTER_CENTER,
            format!("{}°", self.wheel_angle.round() as i32),
            egui::FontId::proportional(14.0),
            egui::Color32::WHITE,
        );
        painter.text(
            center + egui::vec2(0.0, 15.0),
            egui::Align2::CENTER_CENTER,
            gear_txt,
            egui::FontId::proportional(9.5),
            egui::Color32::from_rgb(245, 158, 11),
        );

        // Vector Turn Chevrons (Left / Right) — zero tofu glyphs
        let left_lit = self.lx < -0.06;
        let right_lit = self.lx > 0.06;
        let l_col = if left_lit { egui::Color32::from_rgb(56, 189, 248) } else { egui::Color32::from_rgba_unmultiplied(148, 163, 184, 55) };
        let r_col = if right_lit { egui::Color32::from_rgb(56, 189, 248) } else { egui::Color32::from_rgba_unmultiplied(148, 163, 184, 55) };
        let lx_p = rect.left() + 14.0;
        let rx_p = rect.right() - 14.0;
        painter.add(egui::Shape::convex_polygon(
            vec![egui::pos2(lx_p - 6.0, center.y), egui::pos2(lx_p + 5.0, center.y - 8.0), egui::pos2(lx_p + 5.0, center.y + 8.0)],
            l_col,
            egui::Stroke::NONE,
        ));
        painter.add(egui::Shape::convex_polygon(
            vec![egui::pos2(rx_p + 6.0, center.y), egui::pos2(rx_p - 5.0, center.y - 8.0), egui::pos2(rx_p - 5.0, center.y + 8.0)],
            r_col,
            egui::Stroke::NONE,
        ));

        // Horizontal Steering Force Bar
        let bar_w = rect.width() * 0.78;
        let bar_rect = egui::Rect::from_center_size(
            egui::pos2(center.x, rect.bottom() - 26.0),
            egui::vec2(bar_w, 7.0),
        );
        painter.rect_filled(bar_rect, 4.0, egui::Color32::from_rgb(15, 23, 42));
        let norm = (self.wheel_angle / self.max_steer_deg).clamp(-1.0, 1.0);
        let fill_w = (bar_w * 0.5) * norm.abs();
        if fill_w > 1.0 {
            let fill_r = if norm >= 0.0 {
                egui::Rect::from_min_max(egui::pos2(bar_rect.center().x, bar_rect.top()), egui::pos2(bar_rect.center().x + fill_w, bar_rect.bottom()))
            } else {
                egui::Rect::from_min_max(egui::pos2(bar_rect.center().x - fill_w, bar_rect.top()), egui::pos2(bar_rect.center().x, bar_rect.bottom()))
            };
            painter.rect_filled(fill_r, 3.0, egui::Color32::from_rgb(56, 189, 248));
        }

        // Slide Anchor & Thumb Reticles
        if let (Some(anchor), Some(thumb)) = (self.slide_anchor_pos, self.slide_thumb_pos) {
            painter.circle_stroke(anchor, 16.0, egui::Stroke::new(2.0_f32, egui::Color32::from_rgba_unmultiplied(56, 189, 248, 170)));
            painter.circle_filled(thumb, 18.0, egui::Color32::from_rgba_unmultiplied(56, 189, 248, 90));
            painter.circle_stroke(thumb, 18.0, egui::Stroke::new(2.0_f32, egui::Color32::from_rgb(56, 189, 248)));
        }
    }

    fn draw_flight_hud(&self, ui: &mut egui::Ui, rect: egui::Rect, is_heli: bool) {
        let painter = ui.painter_at(rect);
        painter.rect_filled(rect, 14.0, egui::Color32::from_rgb(8, 13, 22));
        painter.rect_stroke(
            rect,
            14.0,
            egui::Stroke::new(1.2_f32, egui::Color32::from_rgba_unmultiplied(16, 185, 129, 90)),
        );

        let center = rect.center();
        let radius = (rect.width().min(rect.height()) * 0.38).max(40.0);
        let roll_rad = (self.lx * 45.0).to_radians();
        let pitch_px = -self.ly * (radius * 0.65);

        // Artificial Horizon Circle
        painter.circle_filled(center, radius, egui::Color32::from_rgb(10, 20, 32));
        painter.circle_stroke(center, radius, egui::Stroke::new(2.0_f32, egui::Color32::from_rgb(16, 185, 129)));

        // Horizon Line (tilts with roll lx, shifts with pitch ly)
        let h_dir = egui::vec2(roll_rad.cos(), roll_rad.sin());
        let p_off = egui::vec2(-roll_rad.sin(), roll_rad.cos()) * pitch_px;
        let h_center = center + p_off;
        painter.line_segment(
            [h_center - h_dir * (radius * 0.78), h_center + h_dir * (radius * 0.78)],
            egui::Stroke::new(2.5_f32, egui::Color32::from_rgb(52, 211, 153)),
        );

        // Pitch Ladder Bars
        for step in [-0.45_f32, 0.45] {
            let bar_c = center + egui::vec2(-roll_rad.sin(), roll_rad.cos()) * (pitch_px + step * radius);
            painter.line_segment(
                [bar_c - h_dir * (radius * 0.30), bar_c + h_dir * (radius * 0.30)],
                egui::Stroke::new(1.5_f32, egui::Color32::from_rgba_unmultiplied(56, 189, 248, 150)),
            );
        }

        // Fixed Aircraft Reticle in Center
        painter.line_segment([center - egui::vec2(16.0, 0.0), center - egui::vec2(5.0, 0.0)], egui::Stroke::new(2.5_f32, egui::Color32::from_rgb(245, 158, 11)));
        painter.line_segment([center + egui::vec2(5.0, 0.0), center + egui::vec2(16.0, 0.0)], egui::Stroke::new(2.5_f32, egui::Color32::from_rgb(245, 158, 11)));
        painter.circle_filled(center, 3.0, egui::Color32::from_rgb(245, 158, 11));

        // Title & Telemetry Readout
        painter.text(
            egui::pos2(center.x, rect.top() + 14.0),
            egui::Align2::CENTER_CENTER,
            if is_heli { "HELI CYCLIC / YAW" } else { "FLIGHT YOKE / ROLL-PITCH" },
            egui::FontId::proportional(10.0),
            egui::Color32::from_rgb(52, 211, 153),
        );
        painter.text(
            egui::pos2(center.x, rect.bottom() - 14.0),
            egui::Align2::CENTER_CENTER,
            format!("ROLL: {}%  |  PITCH: {}%", (self.lx * 100.0).round() as i32, (self.ly * 100.0).round() as i32),
            egui::FontId::proportional(10.0),
            egui::Color32::from_rgb(56, 189, 248),
        );

        // Slide Anchor & Thumb Reticles
        if let (Some(anchor), Some(thumb)) = (self.slide_anchor_pos, self.slide_thumb_pos) {
            painter.circle_stroke(anchor, 14.0, egui::Stroke::new(2.0_f32, egui::Color32::from_rgba_unmultiplied(52, 211, 153, 170)));
            painter.circle_filled(thumb, 16.0, egui::Color32::from_rgba_unmultiplied(52, 211, 153, 95));
            painter.circle_stroke(thumb, 16.0, egui::Stroke::new(2.0_f32, egui::Color32::from_rgb(52, 211, 153)));
        }
    }

    fn multitouch_pedal(&mut self, ui: &mut egui::Ui, label: &str, is_gas: bool, width: f32, height: f32) {
        let (rect, _) = ui.allocate_exact_size(egui::vec2(width, height), egui::Sense::hover());

        let ptr_id = if is_gas { &mut self.gas_pointer_id } else { &mut self.brake_pointer_id };
        if let Some(id) = *ptr_id {
            if !self.active_touches.contains_key(&id) {
                *ptr_id = None;
            }
        }
        if ptr_id.is_none() {
            for (&id, &pos) in &self.active_touches {
                if rect.contains(pos) {
                    *ptr_id = Some(id);
                    break;
                }
            }
        }

        let val = if let Some(id) = *ptr_id {
            if let Some(&pos) = self.active_touches.get(&id) {
                let raw = ((rect.bottom() - pos.y) / rect.height()).clamp(0.0, 1.0);
                if is_gas {
                    self.cruise_active = false;
                    raw * self.gas_cap
                } else {
                    if raw > 0.08 { self.cruise_active = false; }
                    raw
                }
            } else { 0.0 }
        } else if is_gas && self.cruise_active {
            self.cruise_gas
        } else {
            0.0
        };

        if is_gas { self.gas = val; } else { self.brake = val; }

        let painter = ui.painter_at(rect);
        let accent = if is_gas { egui::Color32::from_rgb(16, 185, 129) } else { egui::Color32::from_rgb(244, 63, 94) };
        let label_col = if is_gas { egui::Color32::from_rgb(110, 231, 183) } else { egui::Color32::from_rgb(253, 164, 175) };
        painter.rect_filled(rect, 14.0, egui::Color32::from_rgb(10, 14, 22));
        painter.rect_stroke(rect, 14.0, egui::Stroke::new(1.5_f32, egui::Color32::from_rgb(38, 50, 72)));
        // Top colored accent bar
        painter.line_segment(
            [egui::pos2(rect.left() + 12.0, rect.top() + 3.0), egui::pos2(rect.right() - 12.0, rect.top() + 3.0)],
            egui::Stroke::new(2.5_f32, accent),
        );

        // Subtle machined pedal grip ribs
        for frac in [0.25_f32, 0.50, 0.75] {
            let y = rect.top() + rect.height() * frac;
            painter.line_segment(
                [egui::pos2(rect.left() + 8.0, y), egui::pos2(rect.right() - 8.0, y)],
                egui::Stroke::new(1.0_f32, egui::Color32::from_rgba_unmultiplied(255, 255, 255, 16)),
            );
        }

        let fill_h = rect.height() * val;
        if fill_h > 2.0 {
            let fill_rect = egui::Rect::from_min_max(egui::pos2(rect.left() + 2.0, rect.bottom() - fill_h), egui::pos2(rect.right() - 2.0, rect.bottom() - 2.0));
            let glow_col = label_col;
            painter.rect_filled(fill_rect, 11.0, accent);
            painter.line_segment(
                [egui::pos2(fill_rect.left() + 4.0, fill_rect.top()), egui::pos2(fill_rect.right() - 4.0, fill_rect.top())],
                egui::Stroke::new(2.5_f32, glow_col),
            );
        }

        painter.text(egui::pos2(rect.center().x, rect.top() + 16.0), egui::Align2::CENTER_CENTER, label, egui::FontId::proportional(10.5), label_col);
        painter.text(egui::pos2(rect.center().x, rect.bottom() - 16.0), egui::Align2::CENTER_CENTER, format!("{}%", (val * 100.0).round() as i32), egui::FontId::proportional(15.0), egui::Color32::WHITE);
    }

    fn paint_multitouch_btn(&self, ui: &mut egui::Ui, label: &str, sub: &str, size: egui::Vec2, is_ebrake: bool) -> bool {
        let (rect, _) = ui.allocate_exact_size(size, egui::Sense::hover());
        let pressed = self.active_touches.values().any(|&p| rect.contains(p));
        let painter = ui.painter_at(rect);
        let fill = if pressed {
            if is_ebrake { egui::Color32::from_rgb(225, 29, 72) } else { egui::Color32::from_rgb(2, 132, 199) }
        } else if is_ebrake {
            egui::Color32::from_rgb(65, 16, 30)
        } else {
            egui::Color32::from_rgb(22, 29, 43)
        };
        let border = if pressed {
            egui::Color32::from_rgb(56, 189, 248)
        } else if is_ebrake {
            egui::Color32::from_rgba_unmultiplied(244, 63, 94, 120)
        } else {
            egui::Color32::from_rgb(45, 58, 80)
        };
        painter.rect_filled(rect, 10.0, fill);
        painter.rect_stroke(rect, 10.0, egui::Stroke::new(1.0_f32, border));
        let led_pos = egui::pos2(rect.right() - 8.0, rect.top() + 8.0);
        painter.circle_filled(
            led_pos,
            2.5,
            if pressed {
                egui::Color32::WHITE
            } else if is_ebrake {
                egui::Color32::from_rgba_unmultiplied(244, 63, 94, 140)
            } else {
                egui::Color32::from_rgba_unmultiplied(148, 163, 184, 70)
            },
        );
        if sub.is_empty() {
            painter.text(rect.center(), egui::Align2::CENTER_CENTER, label, egui::FontId::proportional(11.5), egui::Color32::WHITE);
        } else {
            painter.text(rect.center() - egui::vec2(0.0, 6.0), egui::Align2::CENTER_CENTER, label, egui::FontId::proportional(10.5), egui::Color32::WHITE);
            painter.text(rect.center() + egui::vec2(0.0, 8.0), egui::Align2::CENTER_CENTER, sub, egui::FontId::proportional(8.5), egui::Color32::from_rgb(148, 163, 184));
        }
        pressed
    }

    fn multitouch_btn(&mut self, ui: &mut egui::Ui, label: &str, sub: &str, bit: u16, size: egui::Vec2, is_ebrake: bool) {
        if self.paint_multitouch_btn(ui, label, sub, size, is_ebrake) {
            self.buttons_mask |= 1 << bit;
        }
    }

    fn multitouch_fb_btn(&mut self, ui: &mut egui::Ui, label: &str, sub: &str, bit: u8, size: egui::Vec2, is_ebrake: bool) {
        if self.paint_multitouch_btn(ui, label, sub, size, is_ebrake) {
            self.fb_mask |= 1u32 << bit;
        }
    }

    fn multitouch_stick(&mut self, ui: &mut egui::Ui, label: &str, is_left: bool, size: f32) {
        let (rect, _) = ui.allocate_exact_size(egui::vec2(size, size), egui::Sense::hover());
        let center = rect.center();
        let radius = size * 0.46;
        let max_dist = radius * 0.62;

        let ptr_id = if is_left { &mut self.ls_pointer_id } else { &mut self.rs_pointer_id };
        if let Some(id) = *ptr_id {
            if !self.active_touches.contains_key(&id) { *ptr_id = None; }
        }
        if ptr_id.is_none() {
            for (&id, &pos) in &self.active_touches {
                if rect.contains(pos) { *ptr_id = Some(id); break; }
            }
        }

        let mut offset = egui::Vec2::ZERO;
        if let Some(id) = *ptr_id {
            if let Some(&pos) = self.active_touches.get(&id) {
                let mut d = pos - center;
                let dist = d.length();
                if dist > max_dist { d = d * (max_dist / dist); }
                offset = d;
            }
        }

        let active = ptr_id.is_some();
        let norm_x = offset.x / max_dist;
        let norm_y = -offset.y / max_dist;
        if is_left {
            self.lx = self.compute_steer_output(norm_x);
            self.ly = norm_y.clamp(-1.0, 1.0);
        } else {
            self.rx = norm_x.clamp(-1.0, 1.0);
            self.ry = norm_y.clamp(-1.0, 1.0);
        }

        let painter = ui.painter_at(rect);
        painter.circle_filled(center, radius, egui::Color32::from_rgb(13, 18, 28));
        painter.circle_stroke(center, radius, egui::Stroke::new(2.0_f32, if active { egui::Color32::from_rgb(56, 189, 248) } else { egui::Color32::from_rgb(43, 58, 85) }));
        painter.circle_stroke(center, radius * 0.30, egui::Stroke::new(1.0_f32, egui::Color32::from_rgba_unmultiplied(56, 189, 248, 55)));
        painter.circle_filled(center + offset, radius * 0.44, egui::Color32::from_rgb(35, 48, 70));
        painter.circle_stroke(center + offset, radius * 0.44, egui::Stroke::new(2.0_f32, if active { egui::Color32::from_rgb(56, 189, 248) } else { egui::Color32::from_rgb(82, 99, 127) }));
        painter.text(center + offset, egui::Align2::CENTER_CENTER, label, egui::FontId::proportional(10.0), egui::Color32::WHITE);
    }

    fn draw_steer_curve(&self, ui: &mut egui::Ui) {
        let (rect, _) = ui.allocate_exact_size(egui::vec2(115.0, 74.0), egui::Sense::hover());
        let painter = ui.painter_at(rect);
        painter.rect_filled(rect, 6.0, egui::Color32::from_rgb(6, 9, 15));
        painter.rect_stroke(rect, 6.0, egui::Stroke::new(1.0_f32, egui::Color32::from_rgba_unmultiplied(56, 189, 248, 65)));
        let c = rect.center();
        painter.line_segment([egui::pos2(c.x, rect.top()), egui::pos2(c.x, rect.bottom())], egui::Stroke::new(1.0_f32, egui::Color32::from_rgba_unmultiplied(255, 255, 255, 22)));
        painter.line_segment([egui::pos2(rect.left(), c.y), egui::pos2(rect.right(), c.y)], egui::Stroke::new(1.0_f32, egui::Color32::from_rgba_unmultiplied(255, 255, 255, 22)));

        let mut pts = Vec::with_capacity(32);
        for i in 0..=30 {
            let t = (i as f32 / 30.0) * 2.0 - 1.0;
            let out = self.compute_steer_output(t);
            let x = rect.left() + 4.0 + (i as f32 / 30.0) * (rect.width() - 8.0);
            let y = c.y - out * (rect.height() * 0.5 - 4.0);
            pts.push(egui::pos2(x, y));
        }
        painter.add(egui::Shape::line(pts, egui::Stroke::new(2.0_f32, egui::Color32::from_rgb(56, 189, 248))));
    }
}

impl eframe::App for ApexMobileApp {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        if !self.theme_applied {
            apply_modern_theme(ctx);
            self.theme_applied = true;
        }
        ctx.request_repaint();
        self.update_touches(ctx);
        self.poll_udp_pong();
        // Reset buttons each frame; active touches re-assert pressed buttons cleanly
        self.buttons_mask = 0;
        self.fb_mask = 0;
        self.tilt_smooth_pct.store((self.tilt_smoothing * 100.0).round() as i32, Ordering::Relaxed);

        // Native 200Hz Sensor-Fused Quaternion Tilt & Pitch
        let raw_tilt = self.raw_tilt_centideg.load(Ordering::Relaxed) as f32 / 100.0;
        let raw_pitch = self.raw_pitch_centideg.load(Ordering::Relaxed) as f32 / 100.0;
        if self.tilt_enabled && self.mode != DriveMode::Ps5 && self.slide_pointer_id.is_none() {
            let mut delta = raw_tilt - self.tilt_zero_deg;
            if self.tilt_invert { delta = -delta; }

            let effective = if delta.abs() > self.tilt_deadzone {
                delta.signum() * (delta.abs() - self.tilt_deadzone)
            } else {
                0.0
            };
            let usable = (self.tilt_max_angle - self.tilt_deadzone).max(5.0);
            let norm_tilt = (effective / usable).clamp(-1.0, 1.0);
            // Range-tuned curve: pure linear 1:1 on 30/60 deg, snappy micro-control on 90/180 deg
            let expo = if self.max_steer_deg <= 35.0 {
                1.00
            } else if self.max_steer_deg <= 65.0 {
                1.05
            } else if self.max_steer_deg <= 95.0 {
                1.10
            } else {
                1.25
            };
            let curved_tilt = norm_tilt.signum() * norm_tilt.abs().powf(expo);
            // Direct 200Hz One-Euro angle -> zero secondary filter lag
            self.wheel_angle = self.apply_overturn(curved_tilt) * self.max_steer_deg;

            if self.mode == DriveMode::Plane || self.mode == DriveMode::Heli {
                let mut p_delta = raw_pitch - self.pitch_zero_deg;
                if self.pitch_invert { p_delta = -p_delta; }
                let p_eff = if p_delta.abs() > self.tilt_deadzone {
                    p_delta.signum() * (p_delta.abs() - self.tilt_deadzone)
                } else {
                    0.0
                };
                self.ly = self.compute_steer_output((p_eff / usable).clamp(-1.0, 1.0));
            }
        }

        // Top Telemetry Bar (Clean, Uncluttered & Anti-Misclick Lockable)
        egui::TopBottomPanel::top("top_bar").show(ctx, |ui| {
            #[cfg(target_os = "android")]
            ui.add_space(20.0);
            ui.spacing_mut().interact_size.y = 28.0;
            ui.spacing_mut().item_spacing.x = 8.0;
            ui.horizontal(|ui| {
                #[cfg(target_os = "android")]
                ui.add_space(22.0);
                ui.label(egui::RichText::new("APEXDRIVE").strong().size(13.0).color(egui::Color32::from_rgb(56, 189, 248)));
                if !self.ui_locked {
                    if ui.add(egui::TextEdit::singleline(&mut self.server_ip).desired_width(102.0)).changed() {
                        self.refresh_target_addr();
                    }
                }
                let is_verified = self.connected
                    && self.last_pong_recv.map(|t| t.elapsed().as_secs_f32() < 3.5).unwrap_or(false);
                let (conn_label, dot_col) = if !self.connected {
                    ("CONNECT".to_string(), egui::Color32::from_rgb(244, 63, 94))
                } else if is_verified {
                    (format!("LIVE {}ms", self.ping_ms.unwrap_or(1)), egui::Color32::from_rgb(16, 185, 129))
                } else {
                    ("WAITING".to_string(), egui::Color32::from_rgb(245, 158, 11))
                };
                let (dot_r, _) = ui.allocate_exact_size(egui::vec2(10.0, 28.0), egui::Sense::hover());
                ui.painter().circle_filled(dot_r.center(), 4.5, dot_col);
                let conn_btn = egui::Button::new(
                    egui::RichText::new(conn_label).strong().size(11.5).color(egui::Color32::WHITE),
                )
                .fill(dot_col.linear_multiply(0.28))
                .stroke(egui::Stroke::new(1.0_f32, dot_col))
                .rounding(8.0_f32);
                if ui.add_enabled(!self.ui_locked, conn_btn).clicked() {
                    self.connected = !self.connected;
                    self.last_pong_recv = None;
                    self.ping_ms = None;
                    self.net.ping_ms.store(-1, Ordering::Relaxed);
                    self.net.last_pong_ms.store(0, Ordering::Relaxed);
                    self.refresh_target_addr();
                    self.net.connected.store(self.connected, Ordering::Relaxed);
                    if self.connected {
                        self.net.wake();
                    }
                }
                ui.separator();
                let mode_name = match self.mode {
                    DriveMode::Wheel => "GT WHEEL",
                    DriveMode::Ps5 => "PS5 PAD",
                    DriveMode::Rv => "RV MODE",
                    DriveMode::Plane => "PLANE",
                    DriveMode::Heli => "HELI",
                    DriveMode::Fish => "FISHING",
                    DriveMode::Fernbus => "FERNBUS",
                };
                egui::Frame::none()
                    .fill(egui::Color32::from_rgb(16, 24, 39))
                    .stroke(egui::Stroke::new(1.0_f32, egui::Color32::from_rgb(40, 56, 84)))
                    .rounding(7.0_f32)
                    .inner_margin(egui::Margin::symmetric(8.0, 3.0))
                    .show(ui, |ui| {
                        ui.label(egui::RichText::new(mode_name).strong().size(11.0).color(egui::Color32::from_rgb(226, 232, 240)));
                    });

                if !self.ui_locked {
                    if ui.selectable_label(self.show_game_picker, "GAMES").clicked() {
                        self.show_game_picker = !self.show_game_picker;
                        self.show_tune = false;
                    }
                    if ui.selectable_label(self.tilt_enabled, if self.tilt_enabled { "TILT: ON" } else { "TILT: OFF" }).clicked() {
                        self.tilt_enabled = !self.tilt_enabled;
                        self.tilt_zero_deg = 0.0;
                        self.pitch_zero_deg = 0.0;
                        self.tilt_recenter.store(true, Ordering::Relaxed);
                    }
                    if matches!(self.mode, DriveMode::Wheel | DriveMode::Rv | DriveMode::Fernbus) {
                        if ui.button(format!("+/-{}d", self.max_steer_deg as i32)).clicked() {
                            self.max_steer_deg = match self.max_steer_deg as i32 {
                                90 => 60.0,
                                60 => 30.0,
                                30 => 180.0,
                                _ => 90.0,
                            };
                        }
                    }
                    if ui.selectable_label(self.show_tune, "TUNE").clicked() {
                        self.show_tune = !self.show_tune;
                        self.show_game_picker = false;
                    }
                }

                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    #[cfg(target_os = "android")]
                    ui.add_space(18.0);
                    let lock_lbl = if self.ui_locked { "UNLOCK" } else { "LOCK UI" };
                    if ui.selectable_label(self.ui_locked, lock_lbl).clicked() {
                        self.ui_locked = !self.ui_locked;
                        if self.ui_locked {
                            self.show_tune = false;
                            self.show_game_picker = false;
                        }
                    }
                });
            });
            // RPM / Gas Lightbar
            let bar_r = ui.available_rect_before_wrap();
            let line_r = egui::Rect::from_min_size(bar_r.min, egui::vec2(bar_r.width() * self.gas, 2.5));
            ui.painter().rect_filled(line_r, 0.0, egui::Color32::from_rgb(16, 185, 129));
        });

        // Tune Drawer
        if self.show_tune {
            egui::TopBottomPanel::top("tune_drawer").show(ctx, |ui| {
                ui.horizontal(|ui| {
                    ui.label("PRESETS:");
                    if ui.button("GTA V").clicked() { self.max_steer_deg = 90.0; self.steer_sens = 1.0; self.deadzone_boost = 0.0; self.steer_expo = 1.0; self.tilt_max_angle = 28.0; }
                    if ui.button("FERNBUS").clicked() { self.max_steer_deg = 180.0; self.steer_sens = 1.0; self.deadzone_boost = 0.0; self.steer_expo = 1.0; self.tilt_max_angle = 36.0; }
                    if ui.button("SIM RACE").clicked() { self.max_steer_deg = 180.0; self.steer_sens = 1.0; self.deadzone_boost = 0.04; self.steer_expo = 1.0; self.tilt_max_angle = 42.0; }
                    if ui.button("RV CHILL").clicked() { self.max_steer_deg = 90.0; self.steer_sens = 1.1; self.deadzone_boost = 0.0; self.steer_expo = 0.95; self.tilt_max_angle = 32.0; }
                    if ui.button("DRIFT").clicked() { self.max_steer_deg = 60.0; self.steer_sens = 1.4; self.deadzone_boost = 0.0; self.steer_expo = 0.90; self.tilt_max_angle = 26.0; }
                    ui.separator();
                    ui.checkbox(&mut self.tilt_invert, "Invert Roll");
                    ui.checkbox(&mut self.pitch_invert, "Invert Pitch");
                    ui.checkbox(&mut self.overturn_react, "Overturn React");
                    ui.checkbox(&mut self.drift_assist, "Drift Assist");
                    ui.checkbox(&mut self.speed_steer, "Speed Steer");
                    if ui.button(if self.console_profile == ConsoleProfile::Gta { "Console: GTA V" } else { "Console: SIM" }).clicked() {
                        self.console_profile = if self.console_profile == ConsoleProfile::Gta { ConsoleProfile::Sim } else { ConsoleProfile::Gta };
                    }
                    if ui.button("ZERO TILT").clicked() {
                        self.tilt_zero_deg = 0.0;
                        self.pitch_zero_deg = 0.0;
                        self.tilt_recenter.store(true, Ordering::Relaxed);
                        self.trigger_haptic(25);
                    }
                    if ui.button("TEST VIBE").clicked() { self.trigger_haptic(90); }
                });
                ui.horizontal(|ui| {
                    ui.vertical(|ui| {
                        ui.add(egui::Slider::new(&mut self.wheel_scale, 0.60..=1.45).text("Wheel Size"));
                        ui.add(egui::Slider::new(&mut self.steer_sens, 0.5..=3.0).text("Sens"));
                        ui.add(egui::Slider::new(&mut self.deadzone_boost, 0.0..=0.30).text("DZ Boost"));
                        ui.add(egui::Slider::new(&mut self.steer_expo, 0.5..=2.0).text("Expo"));
                    });
                    ui.vertical(|ui| {
                        ui.add(egui::Slider::new(&mut self.tilt_max_angle, 20.0..=65.0).text("Tilt Max°"));
                        ui.add(egui::Slider::new(&mut self.tilt_smoothing, 0.1..=0.9).text("Tilt Smooth"));
                        ui.add(egui::Slider::new(&mut self.tilt_deadzone, 0.0..=8.0).text("Tilt DZ°"));
                        ui.add(egui::Slider::new(&mut self.haptic_scale, 0.0..=1.5).text("Haptic"));
                    });
                    self.draw_steer_curve(ui);
                });
            });
        }

        // Main View (with side safe-area margins for rounded phone corners / punch-hole)
        egui::CentralPanel::default().show(ctx, |ui| {
            #[cfg(target_os = "android")]
            let side_pad = 20.0_f32;
            #[cfg(not(target_os = "android"))]
            let side_pad = 0.0_f32;
            let avail = ui.available_size() - egui::vec2(side_pad * 2.0, 0.0);
            let col_h = avail.y - 6.0;

            if self.show_game_picker {
                let draw_game_card = |ui: &mut egui::Ui, title: &str, sub: &str, tag: &str, accent: egui::Color32, w: f32, h: f32| -> bool {
                    let (rect, resp) = ui.allocate_exact_size(egui::vec2(w, h), egui::Sense::click());
                    let p = ui.painter_at(rect);
                    let bg = if resp.hovered() || resp.is_pointer_button_down_on() {
                        egui::Color32::from_rgb(20, 30, 48)
                    } else {
                        egui::Color32::from_rgb(13, 18, 29)
                    };
                    p.rect_filled(rect, 12.0, bg);
                    p.rect_stroke(rect, 12.0, egui::Stroke::new(1.2_f32, if resp.hovered() { accent } else { egui::Color32::from_rgb(36, 48, 70) }));
                    p.line_segment(
                        [egui::pos2(rect.left() + 14.0, rect.top() + 3.0), egui::pos2(rect.right() - 14.0, rect.top() + 3.0)],
                        egui::Stroke::new(3.0_f32, accent),
                    );
                    p.text(egui::pos2(rect.left() + 14.0, rect.top() + 20.0), egui::Align2::LEFT_CENTER, tag, egui::FontId::proportional(9.5), accent);
                    p.text(egui::pos2(rect.left() + 14.0, rect.center().y), egui::Align2::LEFT_CENTER, title, egui::FontId::proportional(15.0), egui::Color32::WHITE);
                    p.text(egui::pos2(rect.left() + 14.0, rect.bottom() - 18.0), egui::Align2::LEFT_CENTER, sub, egui::FontId::proportional(10.5), egui::Color32::from_rgb(148, 163, 184));
                    resp.clicked()
                };

                ui.vertical_centered(|ui| {
                    ui.add_space(4.0);
                    ui.label(egui::RichText::new("CHOOSE YOUR GAME").strong().size(16.0).color(egui::Color32::from_rgb(248, 250, 252)));
                    ui.label(egui::RichText::new("Auto-loads optimal controls, curves & anti-misclick layout").size(10.5).color(egui::Color32::from_rgb(148, 163, 184)));
                    ui.add_space(8.0);
                });
                let card_w = (avail.x - 36.0) / 4.0;
                let card_h = (col_h - 68.0) / 2.0;
                ui.horizontal(|ui| {
                    if side_pad > 0.0 { ui.add_space(side_pad); }
                    if draw_game_card(ui, "GTA V", "GT Wheel + Spacebar HB + Telemetry", "DRIVING / STORY", egui::Color32::from_rgb(16, 185, 129), card_w, card_h) {
                        self.mode = DriveMode::Wheel; self.console_profile = ConsoleProfile::Gta;
                        self.max_steer_deg = 90.0; self.steer_sens = 1.0; self.deadzone_boost = 0.0; self.steer_expo = 1.0;
                        self.speed_steer = true; self.show_game_picker = false; self.trigger_haptic(22);
                    }
                    if draw_game_card(ui, "FERNBUS SIM", "Full Coach Cab, Doors, Retarder & Kneel", "COACH SIM", egui::Color32::from_rgb(251, 146, 60), card_w, card_h) {
                        self.mode = DriveMode::Fernbus; self.max_steer_deg = 180.0;
                        self.steer_sens = 1.0; self.deadzone_boost = 0.0; self.steer_expo = 1.0;
                        self.tilt_max_angle = 36.0; self.speed_steer = true;
                        self.show_game_picker = false; self.trigger_haptic(22);
                    }
                    if draw_game_card(ui, "SIM RACING", "Forza / AC • 180d + Speed Steer", "RACING", egui::Color32::from_rgb(245, 158, 11), card_w, card_h) {
                        self.mode = DriveMode::Wheel; self.console_profile = ConsoleProfile::Sim;
                        self.max_steer_deg = 180.0; self.steer_sens = 1.0; self.deadzone_boost = 0.0; self.steer_expo = 1.0;
                        self.speed_steer = true; self.show_game_picker = false; self.trigger_haptic(22);
                    }
                    if draw_game_card(ui, "FISHING PLANET", "Cast, Reel Lock, Strike & Drag", "SIMULATION", egui::Color32::from_rgb(56, 189, 248), card_w, card_h) {
                        self.mode = DriveMode::Fish; self.tilt_enabled = false;
                        self.steer_sens = 1.0; self.deadzone_boost = 0.0; self.steer_expo = 1.0;
                        self.show_game_picker = false; self.trigger_haptic(22);
                    }
                });
                ui.add_space(8.0);
                ui.horizontal(|ui| {
                    if side_pad > 0.0 { ui.add_space(side_pad); }
                    if draw_game_card(ui, "PLANE / YOKE", "2-Axis Gyro Pitch & Roll Yoke", "AVIATION", egui::Color32::from_rgb(52, 211, 153), card_w, card_h) {
                        self.mode = DriveMode::Plane; self.tilt_enabled = true;
                        self.tilt_zero_deg = 0.0; self.pitch_zero_deg = 0.0;
                        self.tilt_recenter.store(true, Ordering::Relaxed);
                        self.show_game_picker = false; self.trigger_haptic(22);
                    }
                    if draw_game_card(ui, "HELICOPTER", "Cyclic Stick, Yaw & Collective", "CHOPPER", egui::Color32::from_rgb(168, 85, 247), card_w, card_h) {
                        self.mode = DriveMode::Heli; self.tilt_enabled = true;
                        self.tilt_zero_deg = 0.0; self.pitch_zero_deg = 0.0;
                        self.tilt_recenter.store(true, Ordering::Relaxed);
                        self.show_game_picker = false; self.trigger_haptic(22);
                    }
                    if draw_game_card(ui, "RV / LONG HAUL", "WASD + Auto Camera Follow", "CAMPER / TRUCK", egui::Color32::from_rgb(45, 212, 191), card_w, card_h) {
                        self.mode = DriveMode::Rv; self.max_steer_deg = 90.0;
                        self.steer_sens = 1.0; self.deadzone_boost = 0.0; self.steer_expo = 1.0;
                        self.show_game_picker = false; self.trigger_haptic(22);
                    }
                    if draw_game_card(ui, "PS5 DUALSENSE", "Full Pad + Dual Multi-Touch Sticks", "GAMEPAD", egui::Color32::from_rgb(59, 130, 246), card_w, card_h) {
                        self.mode = DriveMode::Ps5; self.tilt_enabled = false;
                        self.show_game_picker = false; self.trigger_haptic(22);
                    }
                });
            } else if self.mode == DriveMode::Fish {
                // FISHING PLANET CONTROLLER LAYOUT
                ui.horizontal(|ui| {
                    if side_pad > 0.0 { ui.add_space(side_pad); }
                    let stick_sz = (col_h - 46.0).min(155.0);
                    ui.vertical(|ui| {
                        ui.horizontal(|ui| {
                            self.multitouch_btn(ui, "L1 STRIKE", "Hook", 4, egui::vec2(stick_sz * 0.48, 36.0), false);
                            self.multitouch_btn(ui, "R1 CAST", "Throw", 5, egui::vec2(stick_sz * 0.48, 36.0), false);
                        });
                        self.multitouch_stick(ui, "MOVE", true, stick_sz);
                    });

                    let cw = (avail.x - stick_sz * 2.0 - 155.0).max(160.0);
                    let bw = (cw - 8.0) * 0.5;
                    let bh = (col_h - 24.0) / 5.0;
                    ui.vertical(|ui| {
                        ui.horizontal(|ui| { self.multitouch_btn(ui, "DRAG +", "D-Up", 10, egui::vec2(bw, bh), false); self.multitouch_btn(ui, "SPD +", "D-Right", 13, egui::vec2(bw, bh), false); });
                        ui.horizontal(|ui| { self.multitouch_btn(ui, "DRAG -", "D-Down", 11, egui::vec2(bw, bh), false); self.multitouch_btn(ui, "SPD -", "D-Left", 12, egui::vec2(bw, bh), false); });
                        ui.horizontal(|ui| { self.multitouch_btn(ui, "TRI / Y", "Tackle", 3, egui::vec2(bw, bh), false); self.multitouch_btn(ui, "SQR / X", "Rod/Stand", 2, egui::vec2(bw, bh), false); });
                        ui.horizontal(|ui| { self.multitouch_btn(ui, "CIR / B", "Release", 1, egui::vec2(bw, bh), false); self.multitouch_btn(ui, "VIEW", "Bobber", 9, egui::vec2(bw, bh), false); });
                        self.multitouch_btn(ui, "CRS / A - KEEP FISH / ACTION", "", 0, egui::vec2(bw * 2.0 + 6.0, bh), true);
                    });

                    ui.vertical(|ui| {
                        self.multitouch_btn(ui, "MENU", "Map", 8, egui::vec2(stick_sz, 36.0), false);
                        self.multitouch_stick(ui, "ROD / AIM", false, stick_sz);
                    });

                    ui.vertical(|ui| {
                        ui.horizontal(|ui| {
                            if ui.selectable_label(self.cruise_active, "REEL LOCK").clicked() {
                                self.cruise_active = !self.cruise_active;
                                self.cruise_gas = if self.gas > 0.08 { self.gas } else { 0.85 };
                            }
                        });
                        ui.horizontal(|ui| {
                            self.multitouch_pedal(ui, "L2 / PULL", false, 64.0, col_h - 28.0);
                            self.multitouch_pedal(ui, "R2 / REEL", true, 64.0, col_h - 28.0);
                        });
                    });
                });
            } else if self.mode == DriveMode::Ps5 {
                // PS5 DualSense Layout
                ui.horizontal(|ui| {
                    if side_pad > 0.0 { ui.add_space(side_pad); }
                    self.multitouch_pedal(ui, "L2", false, 58.0, col_h);
                    let side_w = (avail.x - 140.0) * 0.36;
                    ui.vertical(|ui| {
                        self.multitouch_btn(ui, "L1", "", 4, egui::vec2(side_w, 38.0), false);
                        ui.horizontal(|ui| {
                            self.multitouch_btn(ui, "LEFT", "", 12, egui::vec2(side_w * 0.32, 38.0), false);
                            ui.vertical(|ui| {
                                self.multitouch_btn(ui, "UP", "", 10, egui::vec2(side_w * 0.32, 38.0), false);
                                self.multitouch_btn(ui, "DN", "", 11, egui::vec2(side_w * 0.32, 38.0), false);
                            });
                            self.multitouch_btn(ui, "RIGHT", "", 13, egui::vec2(side_w * 0.32, 38.0), false);
                        });
                        self.multitouch_stick(ui, "L3", true, (col_h - 125.0).min(150.0));
                    });

                    let mid_w = (avail.x - 140.0) * 0.24;
                    ui.vertical(|ui| {
                        self.multitouch_btn(ui, "TOUCHPAD", "Camera", 9, egui::vec2(mid_w, col_h * 0.42), false);
                        ui.horizontal(|ui| {
                            self.multitouch_btn(ui, "CREATE", "", 9, egui::vec2(mid_w * 0.48, 34.0), false);
                            self.multitouch_btn(ui, "OPT", "", 8, egui::vec2(mid_w * 0.48, 34.0), false);
                        });
                        ui.horizontal(|ui| {
                            self.multitouch_btn(ui, "L3", "", 6, egui::vec2(mid_w * 0.48, 34.0), false);
                            self.multitouch_btn(ui, "R3", "", 7, egui::vec2(mid_w * 0.48, 34.0), false);
                        });
                    });

                    ui.vertical(|ui| {
                        self.multitouch_btn(ui, "R1", "", 5, egui::vec2(side_w, 38.0), false);
                        ui.horizontal(|ui| {
                            self.multitouch_btn(ui, "SQR", "", 2, egui::vec2(side_w * 0.32, 38.0), false);
                            ui.vertical(|ui| {
                                self.multitouch_btn(ui, "TRI", "", 3, egui::vec2(side_w * 0.32, 38.0), false);
                                self.multitouch_btn(ui, "CRS", "", 0, egui::vec2(side_w * 0.32, 38.0), false);
                            });
                            self.multitouch_btn(ui, "CIR", "", 1, egui::vec2(side_w * 0.32, 38.0), false);
                        });
                        self.multitouch_stick(ui, "R3", false, (col_h - 125.0).min(150.0));
                    });
                    self.multitouch_pedal(ui, "R2", true, 58.0, col_h);
                });
            } else if self.mode == DriveMode::Plane || self.mode == DriveMode::Heli {
                let is_heli = self.mode == DriveMode::Heli;
                ui.horizontal(|ui| {
                    if side_pad > 0.0 { ui.add_space(side_pad); }
                    if self.tilt_enabled {
                        self.multitouch_pedal(ui, if is_heli { "L2 / DESCEND" } else { "L2 / AIRBRAKE" }, false, 98.0, col_h);
                    }

                    let stick_w = if self.tilt_enabled { (avail.x - 220.0) * 0.52 } else { avail.x * 0.42 };
                    let (f_rect, _) = ui.allocate_exact_size(egui::vec2(stick_w, col_h), egui::Sense::hover());

                    // Rudder / Tail Rotor L1 & R1 Paddles at bottom corners of flight HUD
                    let pad_w = 72.0;
                    let pad_h = 38.0;
                    let l_rud_rect = egui::Rect::from_min_size(egui::pos2(f_rect.left() + 6.0, f_rect.bottom() - pad_h - 6.0), egui::vec2(pad_w, pad_h));
                    let r_rud_rect = egui::Rect::from_min_size(egui::pos2(f_rect.right() - pad_w - 6.0, f_rect.bottom() - pad_h - 6.0), egui::vec2(pad_w, pad_h));

                    // 2-Axis Flight Yoke / Cyclic Touch Tracking
                    if let Some(id) = self.slide_pointer_id {
                        if !self.active_touches.contains_key(&id) {
                            self.slide_pointer_id = None;
                            self.slide_anchor_pos = None;
                            self.slide_thumb_pos = None;
                        }
                    }
                    if self.slide_pointer_id.is_none() {
                        for (&id, &pos) in &self.active_touches {
                            if f_rect.contains(pos) && !l_rud_rect.contains(pos) && !r_rud_rect.contains(pos) {
                                self.slide_pointer_id = Some(id);
                                self.slide_anchor_pos = Some(pos);
                                self.slide_thumb_pos = Some(pos);
                                break;
                            }
                        }
                    }
                    if let Some(id) = self.slide_pointer_id {
                        if let Some(&pos) = self.active_touches.get(&id) {
                            if let Some(anchor) = self.slide_anchor_pos {
                                let dx = pos.x - anchor.x;
                                let dy = pos.y - anchor.y;
                                let max_px = (stick_w * 0.34).max(60.0);
                                if !self.tilt_enabled {
                                    self.lx = self.compute_steer_output(self.apply_overturn(dx / max_px));
                                }
                                self.ly = (-dy / max_px).clamp(-1.0, 1.0);
                                self.slide_thumb_pos = Some(pos);
                            }
                        }
                    } else {
                        if !self.tilt_enabled {
                            self.lx *= 0.78;
                            if self.lx.abs() < 0.02 { self.lx = 0.0; }
                            self.ly *= 0.78;
                            if self.ly.abs() < 0.02 { self.ly = 0.0; }
                        }
                    }

                    self.draw_flight_hud(ui, f_rect, is_heli);

                    let lb_down = self.active_touches.values().any(|&p| l_rud_rect.contains(p));
                    let rb_down = self.active_touches.values().any(|&p| r_rud_rect.contains(p));
                    if lb_down { self.buttons_mask |= 1 << 4; }
                    if rb_down { self.buttons_mask |= 1 << 5; }
                    let fp = ui.painter_at(f_rect);
                    fp.rect_filled(l_rud_rect, 8.0, if lb_down { egui::Color32::from_rgb(2, 132, 199) } else { egui::Color32::from_rgb(20, 28, 43) });
                    fp.text(l_rud_rect.center(), egui::Align2::CENTER_CENTER, if is_heli { "L1 YAW ◀" } else { "L1 RUD ◀" }, egui::FontId::proportional(10.0), egui::Color32::WHITE);
                    fp.rect_filled(r_rud_rect, 8.0, if rb_down { egui::Color32::from_rgb(2, 132, 199) } else { egui::Color32::from_rgb(20, 28, 43) });
                    fp.text(r_rud_rect.center(), egui::Align2::CENTER_CENTER, if is_heli { "▶ YAW R1" } else { "▶ RUD R1" }, egui::FontId::proportional(10.0), egui::Color32::WHITE);

                    // Flight Avionics Console
                    let cw = if self.tilt_enabled { (avail.x - 220.0) * 0.46 } else { avail.x * 0.30 };
                    let bw = (cw - 10.0) * 0.5;
                    let bh = (col_h - 24.0) / 5.0;
                    ui.vertical(|ui| {
                        ui.horizontal(|ui| { self.multitouch_btn(ui, "TRI / Y", "Exit Aircraft", 3, egui::vec2(bw, bh), false); self.multitouch_btn(ui, "SQR / X", "Switch Wpn", 2, egui::vec2(bw, bh), false); });
                        ui.horizontal(|ui| { self.multitouch_btn(ui, "L3", if is_heli { "Spotlight" } else { "Land Gear" }, 6, egui::vec2(bw, bh), false); self.multitouch_btn(ui, "TOUCH", "Camera", 9, egui::vec2(bw, bh), false); });
                        ui.horizontal(|ui| { self.multitouch_btn(ui, "CIR / B", "Target View", 1, egui::vec2(bw, bh), false); self.multitouch_btn(ui, "OPTIONS", "Pause/Map", 8, egui::vec2(bw, bh), false); });
                        ui.horizontal(|ui| { self.multitouch_btn(ui, "FLARE", "Countermeas", 10, egui::vec2(bw, bh), false); self.multitouch_btn(ui, "R3", "Look Back", 7, egui::vec2(bw, bh), false); });
                        self.multitouch_btn(ui, if is_heli { "A - FIRE WEAPONS" } else { "A - FIRE / BOOST" }, "", 0, egui::vec2(bw * 2.0 + 8.0, bh), true);
                    });

                    // Throttle / Collective Pedals
                    if self.tilt_enabled {
                        ui.vertical(|ui| {
                            ui.horizontal(|ui| {
                                if ui.selectable_label(self.cruise_active, "THROT LOCK").clicked() {
                                    self.cruise_active = !self.cruise_active;
                                    self.cruise_gas = if self.gas > 0.08 { self.gas } else { 0.75 * self.gas_cap };
                                }
                            });
                            self.multitouch_pedal(ui, if is_heli { "R2 / ASCEND" } else { "R2 / THROTTLE" }, true, 98.0, col_h - 28.0);
                        });
                    } else {
                        let pw = (avail.x * 0.25 - 12.0) * 0.5;
                        ui.vertical(|ui| {
                            ui.horizontal(|ui| {
                                if ui.button(format!("MAX: {}%", (self.gas_cap * 100.0) as i32)).clicked() {
                                    self.gas_cap = if self.gas_cap > 0.99 { 0.75 } else if self.gas_cap > 0.74 { 0.50 } else if self.gas_cap > 0.49 { 0.35 } else { 1.0 };
                                }
                                if ui.selectable_label(self.cruise_active, "CRUISE").clicked() {
                                    self.cruise_active = !self.cruise_active;
                                    self.cruise_gas = if self.gas > 0.08 { self.gas } else { 0.75 * self.gas_cap };
                                }
                            });
                            ui.horizontal(|ui| {
                                self.multitouch_pedal(ui, if is_heli { "L2 / DESCEND" } else { "L2 / AIRBRAKE" }, false, pw, col_h - 28.0);
                                self.multitouch_pedal(ui, if is_heli { "R2 / ASCEND" } else { "R2 / THROTTLE" }, true, pw, col_h - 28.0);
                            });
                        });
                    }
                });
            } else {
                // Wheel / Tilt / RV Layout
                ui.horizontal(|ui| {
                    if side_pad > 0.0 { ui.add_space(side_pad); }
                    if self.tilt_enabled {
                        self.multitouch_pedal(ui, "L2 / BRAKE", false, 102.0, col_h);
                    }

                    let wheel_w = if self.tilt_enabled { (avail.x - 228.0) * 0.52 } else { avail.x * 0.42 };
                    let (w_rect, _) = ui.allocate_exact_size(egui::vec2(wheel_w, col_h), egui::Sense::hover());

                    // Paddles inside top corners of wheel zone
                    let pad_w = 58.0;
                    let pad_h = 34.0;
                    let l_pad_rect = egui::Rect::from_min_size(w_rect.min + egui::vec2(4.0, 4.0), egui::vec2(pad_w, pad_h));
                    let r_pad_rect = egui::Rect::from_min_size(egui::pos2(w_rect.right() - pad_w - 4.0, w_rect.top() + 4.0), egui::vec2(pad_w, pad_h));

                    // Touch-Slide or Rotary Wheel steering (ignoring paddle rects)
                    if let Some(id) = self.slide_pointer_id {
                        if !self.active_touches.contains_key(&id) {
                            self.slide_pointer_id = None;
                            self.slide_anchor_pos = None;
                            self.slide_thumb_pos = None;
                        }
                    }
                    if self.slide_pointer_id.is_none() {
                        for (&id, &pos) in &self.active_touches {
                            if w_rect.contains(pos) && !l_pad_rect.contains(pos) && !r_pad_rect.contains(pos) {
                                self.slide_pointer_id = Some(id);
                                self.slide_anchor_pos = Some(pos);
                                self.slide_thumb_pos = Some(pos);
                                self.rotary_prev_angle = (pos.y - w_rect.center().y).atan2(pos.x - w_rect.center().x).to_degrees();
                                break;
                            }
                        }
                    }
                    if let Some(id) = self.slide_pointer_id {
                        self.drift_assist_active = false;
                        if let Some(&pos) = self.active_touches.get(&id) {
                            if self.steer_touch_mode == SteerTouchMode::Slide {
                                if let Some(anchor) = self.slide_anchor_pos {
                                    let dx = pos.x - anchor.x;
                                    let scale = if self.max_steer_deg <= 35.0 {
                                        0.24
                                    } else if self.max_steer_deg <= 65.0 {
                                        0.27
                                    } else {
                                        0.30
                                    };
                                    let max_px = (wheel_w * scale).max(48.0);
                                    let target_angle = self.apply_overturn(dx / max_px) * self.max_steer_deg;
                                    let diff = target_angle - self.wheel_angle;
                                    let t_alpha = 0.45 + 0.52 * (diff.abs() / 2.5).min(1.0);
                                    self.wheel_angle += diff * t_alpha;
                                    self.slide_thumb_pos = Some(egui::pos2(pos.x, anchor.y));
                                }
                            } else {
                                let new_a = (pos.y - w_rect.center().y).atan2(pos.x - w_rect.center().x).to_degrees();
                                let mut delta = new_a - self.rotary_prev_angle;
                                if delta > 180.0 { delta -= 360.0; }
                                if delta < -180.0 { delta += 360.0; }
                                let target_angle = (self.wheel_angle + delta).clamp(-self.max_steer_deg, self.max_steer_deg);
                                let diff = target_angle - self.wheel_angle;
                                let r_alpha = 0.50 + 0.48 * (diff.abs() / 2.5).min(1.0);
                                self.wheel_angle += diff * r_alpha;
                                self.rotary_prev_angle = new_a;
                            }
                            if self.wheel_angle.abs() > 3.0 {
                                self.last_active_steer_sign = self.wheel_angle.signum();
                            }
                        }
                    } else if !self.tilt_enabled {
                        let telem_active = self.last_gtav_telem.map(|t| t.elapsed().as_secs_f32() < 1.5).unwrap_or(false) && self.gtav_in_car;
                        if self.drift_assist && telem_active && self.gtav_slip > 0.06 {
                            let counter_norm = if self.gtav_slip_dir.abs() > 0.05 {
                                self.gtav_slip_dir
                            } else {
                                -self.last_active_steer_sign * self.gtav_slip
                            };
                            let target = (counter_norm * self.max_steer_deg * 0.85).clamp(-self.max_steer_deg, self.max_steer_deg);
                            self.wheel_angle += (target - self.wheel_angle) * 0.35;
                            self.drift_assist_active = true;
                        } else {
                            self.drift_assist_active = false;
                            self.wheel_angle *= 0.80;
                            if self.wheel_angle.abs() < 0.4 { self.wheel_angle = 0.0; }
                        }
                    } else {
                        self.drift_assist_active = false;
                    }

                    self.draw_wheel(ui, w_rect);

                    // Paint & check Paddles (Shifters in Wheel/RV, Blinkers Y/X in Fernbus)
                    let lb_down = self.active_touches.values().any(|&p| l_pad_rect.contains(p));
                    let rb_down = self.active_touches.values().any(|&p| r_pad_rect.contains(p));
                    if self.mode == DriveMode::Fernbus {
                        if lb_down { self.fb_mask |= 1 << 12; } // 'y' Left Indicator
                        if rb_down { self.fb_mask |= 1 << 13; } // 'x' Right Indicator
                    } else {
                        if lb_down { self.buttons_mask |= 1 << 4; }
                        if rb_down { self.buttons_mask |= 1 << 5; }
                        if lb_down && !self.prev_lb { self.gear_idx = self.gear_idx.saturating_sub(1); }
                        if rb_down && !self.prev_rb { self.gear_idx = (self.gear_idx + 1).min(GEARS.len() - 1); }
                    }
                    self.prev_lb = lb_down;
                    self.prev_rb = rb_down;

                    let wp = ui.painter_at(w_rect);
                    let (l_lbl, r_lbl) = if self.mode == DriveMode::Fernbus {
                        ("< BLINK (Y)", "BLINK (X) >")
                    } else {
                        ("L1 / DN", "R1 / UP")
                    };
                    wp.rect_filled(l_pad_rect, 8.0, if lb_down { egui::Color32::from_rgb(2, 132, 199) } else { egui::Color32::from_rgb(24, 32, 48) });
                    wp.text(l_pad_rect.center(), egui::Align2::CENTER_CENTER, l_lbl, egui::FontId::proportional(9.5), egui::Color32::WHITE);
                    wp.rect_filled(r_pad_rect, 8.0, if rb_down { egui::Color32::from_rgb(2, 132, 199) } else { egui::Color32::from_rgb(24, 32, 48) });
                    wp.text(r_pad_rect.center(), egui::Align2::CENTER_CENTER, r_lbl, egui::FontId::proportional(9.5), egui::Color32::WHITE);

                    // Center Console (with anti-misclick buffer from wheel & pedals)
                    ui.add_space(6.0);
                    let cw = if self.tilt_enabled { (avail.x - 248.0) * 0.45 } else { avail.x * 0.28 };
                    let bw = (cw - 12.0) * 0.5;
                    let bh = (col_h - 30.0) / 5.0;
                    ui.vertical(|ui| {
                        if self.mode == DriveMode::Fernbus {
                            ui.horizontal(|ui| {
                                let tab_w = (cw - 12.0) * 0.5;
                                if ui.add_sized([tab_w, 24.0], egui::SelectableLabel::new(self.fernbus_tab == FernbusTab::CabDrive, "CAB / DRIVE")).clicked() {
                                    self.fernbus_tab = FernbusTab::CabDrive;
                                }
                                if ui.add_sized([tab_w, 24.0], egui::SelectableLabel::new(self.fernbus_tab == FernbusTab::DoorsCam, "DOORS / CAM")).clicked() {
                                    self.fernbus_tab = FernbusTab::DoorsCam;
                                }
                            });
                            let fb_h = (col_h - 56.0) / 7.0;
                            let bw3 = (cw - 14.0) / 3.0;
                            if self.fernbus_tab == FernbusTab::CabDrive {
                                ui.horizontal(|ui| { self.multitouch_fb_btn(ui, "IGNITION", "I", 1, egui::vec2(bw, fb_h), false); self.multitouch_fb_btn(ui, "START ENG", "E", 2, egui::vec2(bw, fb_h), false); });
                                ui.horizontal(|ui| { self.multitouch_fb_btn(ui, "DRIVE (D)", "PgUp", 3, egui::vec2(bw, fb_h), false); self.multitouch_fb_btn(ui, "REV (R)", "PgDn", 4, egui::vec2(bw, fb_h), false); });
                                ui.horizontal(|ui| { self.multitouch_fb_btn(ui, "RETARD -", "Comma", 5, egui::vec2(bw, fb_h), false); self.multitouch_fb_btn(ui, "RETARD +", "Period", 6, egui::vec2(bw, fb_h), false); });
                                ui.horizontal(|ui| { self.multitouch_fb_btn(ui, "LIGHTS +", "L", 9, egui::vec2(bw, fb_h), false); self.multitouch_fb_btn(ui, "HI BEAM", "F", 11, egui::vec2(bw, fb_h), false); });
                                ui.horizontal(|ui| { self.multitouch_fb_btn(ui, "WIPER -", "F3", 16, egui::vec2(bw, fb_h), false); self.multitouch_fb_btn(ui, "WIPER +", "F4", 17, egui::vec2(bw, fb_h), false); });
                                ui.horizontal(|ui| { self.multitouch_fb_btn(ui, "HORN", "H", 15, egui::vec2(bw, fb_h), false); self.multitouch_fb_btn(ui, "HAZARD", ";", 14, egui::vec2(bw, fb_h), false); });
                                self.multitouch_fb_btn(ui, "SPACE - PARKING BRAKE", "", 0, egui::vec2(bw * 2.0 + 6.0, fb_h), true);
                            } else {
                                ui.horizontal(|ui| { self.multitouch_fb_btn(ui, "DOOR 1", "F9", 20, egui::vec2(bw, fb_h), false); self.multitouch_fb_btn(ui, "DOOR 2", "F10", 21, egui::vec2(bw, fb_h), false); });
                                ui.horizontal(|ui| { self.multitouch_fb_btn(ui, "DOOR 3", "F11", 22, egui::vec2(bw, fb_h), false); self.multitouch_fb_btn(ui, "LIGHTS -", "K", 10, egui::vec2(bw, fb_h), false); });
                                ui.horizontal(|ui| { self.multitouch_fb_btn(ui, "LUGG L", "Num4", 23, egui::vec2(bw, fb_h), false); self.multitouch_fb_btn(ui, "LUGG R", "Num7", 24, egui::vec2(bw, fb_h), false); });
                                ui.horizontal(|ui| { self.multitouch_fb_btn(ui, "KNEEL UP", "F7", 18, egui::vec2(bw, fb_h), false); self.multitouch_fb_btn(ui, "KNEEL DN", "F8", 19, egui::vec2(bw, fb_h), false); });
                                ui.horizontal(|ui| {
                                    self.multitouch_fb_btn(ui, "EXT 1", "Cam", 25, egui::vec2(bw3, fb_h), false);
                                    self.multitouch_fb_btn(ui, "CAB 2", "Cam", 26, egui::vec2(bw3, fb_h), false);
                                    self.multitouch_fb_btn(ui, "PASS 0", "Cam", 29, egui::vec2(bw3, fb_h), false);
                                });
                                ui.horizontal(|ui| {
                                    self.multitouch_fb_btn(ui, "LOOK L", "3", 27, egui::vec2(bw3, fb_h), false);
                                    self.multitouch_fb_btn(ui, "LOOK R", "4", 28, egui::vec2(bw3, fb_h), false);
                                    self.multitouch_fb_btn(ui, "SEAT", "C", 30, egui::vec2(bw3, fb_h), false);
                                });
                                ui.horizontal(|ui| {
                                    self.multitouch_fb_btn(ui, "CRUISE", "T", 8, egui::vec2(bw3, fb_h), false);
                                    self.multitouch_fb_btn(ui, "RETARD", "R", 7, egui::vec2(bw3, fb_h), false);
                                    self.multitouch_fb_btn(ui, "DEST", "Z", 31, egui::vec2(bw3, fb_h), false);
                                });
                            }
                        } else {
                            let (l_y, l_x, l_ls, l_bk, l_b, l_st, l_up, l_rs) = if self.console_profile == ConsoleProfile::Gta {
                                (("OPTIONS", "Pause"), ("TOUCH", "Camera"), ("RADIO", "Next"), ("R3", "Duck"), ("TRI / Y", "Exit Car"), ("SQR / X", "Light/Wpn"), ("L3", "Horn"), ("CIR / B", "Look Back"))
                            } else {
                                (("MENU", "Pause"), ("VIEW", "Cockpit"), ("PIT", "Pit/Cruise"), ("R3", "R Blinker"), ("TRI / Y", "High Beam"), ("SQR / X", "Wipers"), ("L3", "Air Horn"), ("CIR / B", "L Blinker"))
                            };
                            ui.horizontal(|ui| { self.multitouch_btn(ui, l_y.0, l_y.1, 8, egui::vec2(bw, bh), false); self.multitouch_btn(ui, l_x.0, l_x.1, 9, egui::vec2(bw, bh), false); });
                            ui.horizontal(|ui| { self.multitouch_btn(ui, l_ls.0, l_ls.1, 10, egui::vec2(bw, bh), false); self.multitouch_btn(ui, l_bk.0, l_bk.1, 7, egui::vec2(bw, bh), false); });
                            ui.horizontal(|ui| { self.multitouch_btn(ui, l_b.0, l_b.1, 3, egui::vec2(bw, bh), false); self.multitouch_btn(ui, l_st.0, l_st.1, 2, egui::vec2(bw, bh), false); });
                            ui.horizontal(|ui| { self.multitouch_btn(ui, l_up.0, l_up.1, 6, egui::vec2(bw, bh), false); self.multitouch_btn(ui, l_rs.0, l_rs.1, 1, egui::vec2(bw, bh), false); });
                            ui.add_space(4.0);
                            self.multitouch_btn(ui, "SPACE / A - HAND BRAKE", "", 0, egui::vec2(bw * 2.0 + 6.0, bh), true);
                        }
                    });
                    ui.add_space(6.0);

                    // Pedals
                    if self.tilt_enabled {
                        ui.vertical(|ui| {
                            ui.horizontal(|ui| {
                                if ui.button(format!("{}%", (self.gas_cap * 100.0) as i32)).clicked() {
                                    self.gas_cap = if self.gas_cap > 0.99 { 0.75 } else if self.gas_cap > 0.74 { 0.50 } else if self.gas_cap > 0.49 { 0.35 } else { 1.0 };
                                }
                                if ui.selectable_label(self.cruise_active, "CRUISE").clicked() {
                                    self.cruise_active = !self.cruise_active;
                                    self.cruise_gas = if self.gas > 0.08 { self.gas } else { 0.55 * self.gas_cap };
                                }
                            });
                            self.multitouch_pedal(ui, "R2 / GAS", true, 102.0, col_h - 28.0);
                        });
                    } else {
                        let pw = (avail.x * 0.25 - 12.0) * 0.5;
                        ui.vertical(|ui| {
                            ui.horizontal(|ui| {
                                if ui.button(format!("{}%", (self.gas_cap * 100.0) as i32)).clicked() {
                                    self.gas_cap = if self.gas_cap > 0.99 { 0.75 } else if self.gas_cap > 0.74 { 0.50 } else if self.gas_cap > 0.49 { 0.35 } else { 1.0 };
                                }
                                if ui.selectable_label(self.cruise_active, "CRUISE").clicked() {
                                    self.cruise_active = !self.cruise_active;
                                    self.cruise_gas = if self.gas > 0.08 { self.gas } else { 0.55 * self.gas_cap };
                                }
                                if ui.button(if self.steer_touch_mode == SteerTouchMode::Slide { "SLIDE" } else { "WHEEL" }).clicked() {
                                    self.steer_touch_mode = if self.steer_touch_mode == SteerTouchMode::Slide { SteerTouchMode::Rotary } else { SteerTouchMode::Slide };
                                }
                            });
                            ui.horizontal(|ui| {
                                self.multitouch_pedal(ui, "L2 / BRAKE", false, pw, col_h - 28.0);
                                self.multitouch_pedal(ui, "R2 / GAS", true, pw, col_h - 28.0);
                            });
                        });
                    }
                });
            }
        });

        if matches!(self.mode, DriveMode::Wheel | DriveMode::Rv | DriveMode::Fernbus) {
            let raw_norm = (self.wheel_angle / self.max_steer_deg).clamp(-1.0, 1.0);
            self.lx = self.compute_steer_output(raw_norm);
        } else if (self.mode == DriveMode::Plane || self.mode == DriveMode::Heli) && self.tilt_enabled {
            let raw_norm = (self.wheel_angle / self.max_steer_deg).clamp(-1.0, 1.0);
            self.lx = self.compute_steer_output(raw_norm);
        }
        // Trigger a crisp 20ms haptic tap whenever a new button/paddle is pressed
        let newly_pressed = self.buttons_mask & !self.prev_buttons_mask;
        let newly_fb = self.fb_mask & !self.prev_fb_mask;
        if newly_pressed != 0 || newly_fb != 0 {
            self.trigger_haptic(20);
        }
        self.prev_buttons_mask = self.buttons_mask;
        self.prev_fb_mask = self.fb_mask;

        self.send_udp_16b();
    }
}

#[cfg(not(target_os = "android"))]
impl ApexMobileApp {
    pub fn for_desktop_preview(show_picker: bool) -> Self {
        let mut app = Self::default();
        app.show_game_picker = show_picker;
        app.wheel_angle = -18.0;
        app.gas = 0.68;
        app.gear_idx = 5;
        app
    }
}

#[cfg(target_os = "android")]
#[no_mangle]
fn android_main(app: android_activity::AndroidApp) {
    use winit::platform::android::EventLoopBuilderExtAndroid;
    let options = eframe::NativeOptions {
        event_loop_builder: Some(Box::new(move |builder| {
            builder.with_android_app(app);
        })),
        ..Default::default()
    };
    let _ = eframe::run_native(
        "ApexDrive Native",
        options,
        Box::new(|_cc| Ok(Box::new(ApexMobileApp::default()))),
    );
}
