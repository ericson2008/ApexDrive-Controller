use eframe::egui;
use std::{
    net::UdpSocket as StdUdpSocket,
    os::windows::process::CommandExt,
    process::Command,
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc, Mutex,
    },
    time::Instant,
};
use tray_icon::{
    menu::{Menu, MenuEvent, MenuItem, PredefinedMenuItem},
    Icon as TrayIconData, MouseButton, MouseButtonState, TrayIcon, TrayIconBuilder,
    TrayIconEvent,
};

const CREATE_NO_WINDOW: u32 = 0x0800_0000;

pub struct LiveStats {
    pub vigem_ready: bool,
    pub vigem_error: Option<String>,
    pub udp_bound: bool,
    pub http_bound: bool,
    pub udp_peer: Option<String>,
    pub last_udp_pkt: Option<Instant>,
    pub ws_clients: usize,
    pub last_ws_pkt: Option<Instant>,
    pub packets_rx: u64,
    pub mode: u8,
    pub lx: f32,
    pub ly: f32,
    pub rx: f32,
    pub ry: f32,
    pub gas: f32,
    pub brake: f32,
    pub buttons_mask: u16,
    pub gtav_active: bool,
    pub last_gtav_pkt: Option<Instant>,
    pub gtav_speed_kmh: u16,
    pub gtav_gear: u8,
    pub gtav_rpm: f32,
}

impl Default for LiveStats {
    fn default() -> Self {
        Self {
            vigem_ready: false,
            vigem_error: None,
            udp_bound: false,
            http_bound: false,
            udp_peer: None,
            last_udp_pkt: None,
            ws_clients: 0,
            last_ws_pkt: None,
            packets_rx: 0,
            mode: 0,
            lx: 0.0,
            ly: 0.0,
            rx: 0.0,
            ry: 0.0,
            gas: 0.0,
            brake: 0.0,
            buttons_mask: 0,
            gtav_active: false,
            last_gtav_pkt: None,
            gtav_speed_kmh: 0,
            gtav_gear: 1,
            gtav_rpm: 0.0,
        }
    }
}

pub fn get_primary_ip() -> String {
    if let Ok(sock) = StdUdpSocket::bind("0.0.0.0:0") {
        if sock.connect("8.8.8.8:80").is_ok() {
            if let Ok(addr) = sock.local_addr() {
                return addr.ip().to_string();
            }
        }
    }
    "127.0.0.1".to_string()
}

pub fn detect_local_ips() -> Vec<String> {
    let primary = get_primary_ip();
    let mut ips = Vec::new();
    if primary != "127.0.0.1" {
        ips.push(primary.clone());
    }
    if let Ok(out) = Command::new("ipconfig")
        .creation_flags(CREATE_NO_WINDOW)
        .output()
    {
        let text = String::from_utf8_lossy(&out.stdout);
        for line in text.lines() {
            if line.contains("IPv4") {
                if let Some((_, rhs)) = line.rsplit_once(':') {
                    let ip = rhs.trim().trim_end_matches("(Preferred)").trim().to_string();
                    if !ip.is_empty() && ip != "127.0.0.1" && !ips.contains(&ip) {
                        ips.push(ip);
                    }
                }
            }
        }
    }
    if ips.is_empty() {
        ips.push(primary);
    }
    ips
}

pub fn make_app_icon_rgba() -> (Vec<u8>, u32, u32) {
    let size = 32u32;
    let mut rgba = vec![0u8; (size * size * 4) as usize];
    let c = 15.5_f32;
    for y in 0..size {
        for x in 0..size {
            let dx = x as f32 - c;
            let dy = y as f32 - c;
            let dist = (dx * dx + dy * dy).sqrt();
            let idx = ((y * size + x) * 4) as usize;
            if dist <= 15.0 {
                // Background circle
                let mut col = [10u8, 18, 32, 255];
                // Outer cyan steering rim
                if (10.2..=13.5).contains(&dist) {
                    col = [56, 189, 248, 255];
                }
                // Center hub
                if dist <= 3.6 {
                    col = [16, 185, 129, 255];
                }
                // Horizontal spokes + bottom spoke
                if (3.2..=10.5).contains(&dist) && (dy.abs() <= 1.5 || (dy > 0.0 && dx.abs() <= 1.5)) {
                    col = [226, 232, 240, 255];
                }
                // Anti-aliased outer edge
                if dist > 14.0 {
                    let alpha = ((15.0 - dist).clamp(0.0, 1.0) * 255.0) as u8;
                    col[3] = alpha;
                }
                rgba[idx..idx + 4].copy_from_slice(&col);
            }
        }
    }
    (rgba, size, size)
}

pub struct ServerGuiApp {
    stats: Arc<Mutex<LiveStats>>,
    shutdown: Arc<AtomicBool>,
    allow_quit: Arc<AtomicBool>,
    ips: Vec<String>,
    selected_ip_idx: usize,
    http_port: u16,
    udp_port: u16,
    gtav_port: u16,
    copied_msg: Option<(String, Instant)>,
    theme_applied: bool,
    _tray: Option<TrayIcon>,
}

fn wide_null(s: &str) -> Vec<u16> {
    s.encode_utf16().chain(std::iter::once(0)).collect()
}

fn force_show_apex_window() {
    unsafe {
        use windows_sys::Win32::UI::WindowsAndMessaging::{
            FindWindowW, SetForegroundWindow, ShowWindow, SW_RESTORE, SW_SHOW,
        };
        let title = wide_null("ApexDrive Server");
        let hwnd = FindWindowW(std::ptr::null(), title.as_ptr());
        if !hwnd.is_null() {
            ShowWindow(hwnd, SW_SHOW);
            ShowWindow(hwnd, SW_RESTORE);
            SetForegroundWindow(hwnd);
        }
    }
}

impl ServerGuiApp {
    pub fn new(
        ctx: egui::Context,
        stats: Arc<Mutex<LiveStats>>,
        shutdown: Arc<AtomicBool>,
        http_port: u16,
        udp_port: u16,
        gtav_port: u16,
    ) -> Self {
        let ips = detect_local_ips();
        let allow_quit = Arc::new(AtomicBool::new(false));
        let menu = Menu::new();
        let open_item = MenuItem::new("Open ApexDrive Dashboard", true, None);
        let copy_item = MenuItem::new("Copy Connect IP", true, None);
        let joy_item = MenuItem::new("Open Windows Gamepad Test (joy.cpl)", true, None);
        let quit_item = MenuItem::new("Quit ApexDrive Server", true, None);

        let menu_open_id = open_item.id().clone();
        let menu_copy_id = copy_item.id().clone();
        let menu_joy_id = joy_item.id().clone();
        let menu_quit_id = quit_item.id().clone();

        let _ = menu.append(&open_item);
        let _ = menu.append(&copy_item);
        let _ = menu.append(&joy_item);
        let _ = menu.append(&PredefinedMenuItem::separator());
        let _ = menu.append(&quit_item);

        let (rgba, w, h) = make_app_icon_rgba();
        let tray = TrayIconData::from_rgba(rgba, w, h).ok().and_then(|icon| {
            TrayIconBuilder::new()
                .with_menu(Box::new(menu))
                .with_tooltip("ApexDrive Server — Running in Tray")
                .with_icon(icon)
                .build()
                .ok()
        });

        // Background thread for tray icon clicks (works even when window is hidden!)
        let ctx_tray = ctx.clone();
        std::thread::spawn(move || {
            let rx = TrayIconEvent::receiver();
            while let Ok(ev) = rx.recv() {
                match ev {
                    TrayIconEvent::Click {
                        button: MouseButton::Left,
                        button_state: MouseButtonState::Up,
                        ..
                    }
                    | TrayIconEvent::DoubleClick {
                        button: MouseButton::Left,
                        ..
                    } => {
                        Self::show_window(&ctx_tray);
                    }
                    _ => {}
                }
            }
        });

        // Background thread for tray menu clicks (works even when window is hidden!)
        let ctx_menu = ctx.clone();
        let allow_quit_menu = allow_quit.clone();
        let shutdown_menu = shutdown.clone();
        let primary_ip = ips.first().cloned().unwrap_or_else(|| "127.0.0.1".to_string());
        std::thread::spawn(move || {
            let rx = MenuEvent::receiver();
            while let Ok(ev) = rx.recv() {
                if ev.id == menu_open_id {
                    Self::show_window(&ctx_menu);
                } else if ev.id == menu_copy_id {
                    ctx_menu.copy_text(primary_ip.clone());
                    ctx_menu.request_repaint();
                } else if ev.id == menu_joy_id {
                    Self::open_joy_cpl();
                } else if ev.id == menu_quit_id {
                    allow_quit_menu.store(true, Ordering::Relaxed);
                    shutdown_menu.store(true, Ordering::Relaxed);
                    Self::show_window(&ctx_menu);
                    ctx_menu.send_viewport_cmd(egui::ViewportCommand::Close);
                    ctx_menu.request_repaint();
                    std::thread::sleep(std::time::Duration::from_millis(350));
                    std::process::exit(0);
                }
            }
        });

        Self {
            stats,
            shutdown,
            allow_quit,
            ips,
            selected_ip_idx: 0,
            http_port,
            udp_port,
            gtav_port,
            copied_msg: None,
            theme_applied: false,
            _tray: tray,
        }
    }

    fn current_ip(&self) -> &str {
        self.ips
            .get(self.selected_ip_idx)
            .map(String::as_str)
            .unwrap_or("127.0.0.1")
    }

    fn apply_theme(ctx: &egui::Context) {
        let mut style = (*ctx.style()).clone();
        style.visuals = egui::Visuals::dark();
        style.visuals.panel_fill = egui::Color32::from_rgb(7, 11, 18);
        style.visuals.window_fill = egui::Color32::from_rgb(10, 15, 24);
        style.visuals.widgets.noninteractive.bg_fill = egui::Color32::from_rgb(15, 22, 35);
        style.visuals.widgets.inactive.bg_fill = egui::Color32::from_rgb(22, 31, 48);
        style.visuals.widgets.hovered.bg_fill = egui::Color32::from_rgb(30, 44, 68);
        style.visuals.widgets.active.bg_fill = egui::Color32::from_rgb(2, 132, 199);
        style.visuals.selection.bg_fill = egui::Color32::from_rgb(2, 132, 199);
        style.spacing.item_spacing = egui::vec2(8.0, 8.0);
        style.spacing.button_padding = egui::vec2(10.0, 6.0);
        ctx.set_style(style);
    }

    fn show_window(ctx: &egui::Context) {
        force_show_apex_window();
        ctx.send_viewport_cmd(egui::ViewportCommand::Visible(true));
        ctx.send_viewport_cmd(egui::ViewportCommand::Minimized(false));
        ctx.send_viewport_cmd(egui::ViewportCommand::Focus);
        ctx.request_repaint();
    }

    fn hide_to_tray(ctx: &egui::Context) {
        ctx.send_viewport_cmd(egui::ViewportCommand::Visible(false));
    }

    fn open_joy_cpl() {
        let _ = Command::new("control")
            .arg("joy.cpl")
            .creation_flags(CREATE_NO_WINDOW)
            .spawn();
    }

    fn draw_card(ui: &mut egui::Ui, add_contents: impl FnOnce(&mut egui::Ui)) {
        egui::Frame::none()
            .fill(egui::Color32::from_rgb(12, 18, 30))
            .stroke(egui::Stroke::new(1.0_f32, egui::Color32::from_rgb(30, 42, 64)))
            .rounding(12.0_f32)
            .inner_margin(egui::Margin::same(14.0))
            .show(ui, add_contents);
    }

    fn draw_pill(ui: &mut egui::Ui, text: &str, color: egui::Color32) {
        egui::Frame::none()
            .fill(color.linear_multiply(0.16))
            .stroke(egui::Stroke::new(1.0_f32, color))
            .rounding(8.0_f32)
            .inner_margin(egui::Margin::symmetric(8.0, 3.0))
            .show(ui, |ui| {
                ui.label(egui::RichText::new(text).strong().size(11.0).color(color));
            });
    }

    fn draw_bipolar_bar(ui: &mut egui::Ui, label: &str, val: f32) {
        ui.horizontal(|ui| {
            ui.label(
                egui::RichText::new(format!("{label:<5}"))
                    .monospace()
                    .size(11.5)
                    .color(egui::Color32::from_rgb(148, 163, 184)),
            );
            let avail_w = (ui.available_width() - 56.0).max(80.0);
            let (rect, _) = ui.allocate_exact_size(egui::vec2(avail_w, 13.0), egui::Sense::hover());
            let p = ui.painter_at(rect);
            p.rect_filled(rect, 5.0_f32, egui::Color32::from_rgb(18, 26, 42));
            p.rect_stroke(rect, 5.0_f32, egui::Stroke::new(1.0_f32, egui::Color32::from_rgb(32, 44, 66)));
            let cx = rect.center().x;
            p.line_segment(
                [egui::pos2(cx, rect.top() + 1.0), egui::pos2(cx, rect.bottom() - 1.0)],
                egui::Stroke::new(1.0_f32, egui::Color32::from_rgb(71, 85, 105)),
            );
            let clamped = val.clamp(-1.0, 1.0);
            if clamped.abs() > 0.01 {
                let half = rect.width() * 0.5 - 2.0;
                let bar_r = if clamped > 0.0 {
                    egui::Rect::from_min_max(
                        egui::pos2(cx, rect.top() + 2.0),
                        egui::pos2(cx + half * clamped, rect.bottom() - 2.0),
                    )
                } else {
                    egui::Rect::from_min_max(
                        egui::pos2(cx + half * clamped, rect.top() + 2.0),
                        egui::pos2(cx, rect.bottom() - 2.0),
                    )
                };
                p.rect_filled(bar_r, 3.0_f32, egui::Color32::from_rgb(56, 189, 248));
            }
            ui.label(
                egui::RichText::new(format!("{:+4.0}%", clamped * 100.0))
                    .monospace()
                    .size(11.5)
                    .color(egui::Color32::from_rgb(226, 232, 240)),
            );
        });
    }

    fn draw_level_bar(ui: &mut egui::Ui, label: &str, val: f32, color: egui::Color32) {
        ui.horizontal(|ui| {
            ui.label(
                egui::RichText::new(format!("{label:<5}"))
                    .monospace()
                    .size(11.5)
                    .color(egui::Color32::from_rgb(148, 163, 184)),
            );
            let avail_w = (ui.available_width() - 56.0).max(80.0);
            let (rect, _) = ui.allocate_exact_size(egui::vec2(avail_w, 13.0), egui::Sense::hover());
            let p = ui.painter_at(rect);
            p.rect_filled(rect, 5.0_f32, egui::Color32::from_rgb(18, 26, 42));
            p.rect_stroke(rect, 5.0_f32, egui::Stroke::new(1.0_f32, egui::Color32::from_rgb(32, 44, 66)));
            let clamped = val.clamp(0.0, 1.0);
            if clamped > 0.01 {
                let fill = egui::Rect::from_min_size(
                    egui::pos2(rect.left() + 2.0, rect.top() + 2.0),
                    egui::vec2((rect.width() - 4.0) * clamped, rect.height() - 4.0),
                );
                p.rect_filled(fill, 3.0_f32, color);
            }
            ui.label(
                egui::RichText::new(format!("{:4.0}%", clamped * 100.0))
                    .monospace()
                    .size(11.5)
                    .color(egui::Color32::from_rgb(226, 232, 240)),
            );
        });
    }
}

impl eframe::App for ServerGuiApp {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        if !self.theme_applied {
            Self::apply_theme(ctx);
            self.theme_applied = true;
        }

        // Intercept window 'X' close button -> hide to system tray instead of exiting
        if ctx.input(|i| i.viewport().close_requested()) && !self.allow_quit.load(Ordering::Relaxed) {
            ctx.send_viewport_cmd(egui::ViewportCommand::CancelClose);
            Self::hide_to_tray(ctx);
        }

        ctx.request_repaint_after(std::time::Duration::from_millis(80));

        let snap = {
            let s = self.stats.lock().unwrap();
            (
                s.vigem_ready,
                s.vigem_error.clone(),
                s.udp_bound,
                s.http_bound,
                s.udp_peer.clone(),
                s.last_udp_pkt,
                s.ws_clients,
                s.last_ws_pkt,
                s.packets_rx,
                s.mode,
                s.lx,
                s.ly,
                s.rx,
                s.ry,
                s.gas,
                s.brake,
                s.buttons_mask,
                s.gtav_active,
                s.last_gtav_pkt,
                s.gtav_speed_kmh,
                s.gtav_gear,
                s.gtav_rpm,
            )
        };
        let (
            vigem_ready,
            vigem_error,
            udp_bound,
            http_bound,
            udp_peer,
            last_udp_pkt,
            ws_clients,
            last_ws_pkt,
            packets_rx,
            mode,
            lx,
            ly,
            rx,
            ry,
            gas,
            brake,
            buttons_mask,
            gtav_active,
            last_gtav_pkt,
            gtav_speed_kmh,
            gtav_gear,
            gtav_rpm,
        ) = snap;

        let udp_live = last_udp_pkt
            .map(|t| t.elapsed().as_secs_f32() < 4.0)
            .unwrap_or(false);
        let ws_live = ws_clients > 0
            || last_ws_pkt
                .map(|t| t.elapsed().as_secs_f32() < 4.0)
                .unwrap_or(false);
        let gtav_live = gtav_active
            && last_gtav_pkt
                .map(|t| t.elapsed().as_secs_f32() < 3.0)
                .unwrap_or(false);

        egui::CentralPanel::default().show(ctx, |ui| {
            // Header
            ui.horizontal(|ui| {
                ui.label(
                    egui::RichText::new("APEXDRIVE")
                        .strong()
                        .size(20.0)
                        .color(egui::Color32::from_rgb(56, 189, 248)),
                );
                ui.label(
                    egui::RichText::new("SERVER")
                        .strong()
                        .size(20.0)
                        .color(egui::Color32::from_rgb(226, 232, 240)),
                );
                ui.add_space(6.0);
                let (badge_txt, badge_col) = if vigem_ready {
                    ("XINPUT SLOT 0 • ONLINE", egui::Color32::from_rgb(16, 185, 129))
                } else if vigem_error.is_some() {
                    ("VIGEM ERROR", egui::Color32::from_rgb(244, 63, 94))
                } else {
                    ("STARTING...", egui::Color32::from_rgb(245, 158, 11))
                };
                Self::draw_pill(ui, badge_txt, badge_col);

                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if ui
                        .add(
                            egui::Button::new(
                                egui::RichText::new("Quit")
                                    .size(12.0)
                                    .color(egui::Color32::from_rgb(253, 164, 175)),
                            )
                            .fill(egui::Color32::from_rgb(65, 16, 30)),
                        )
                        .clicked()
                    {
                        self.allow_quit.store(true, Ordering::Relaxed);
                        self.shutdown.store(true, Ordering::Relaxed);
                        ctx.send_viewport_cmd(egui::ViewportCommand::Close);
                    }
                    if ui.button("Hide to Tray").clicked() {
                        Self::hide_to_tray(ctx);
                    }
                });
            });

            if let Some(err) = vigem_error {
                ui.add_space(6.0);
                egui::Frame::none()
                    .fill(egui::Color32::from_rgb(65, 16, 30))
                    .stroke(egui::Stroke::new(1.0_f32, egui::Color32::from_rgb(244, 63, 94)))
                    .rounding(10.0_f32)
                    .inner_margin(egui::Margin::same(10.0))
                    .show(ui, |ui| {
                        ui.label(
                            egui::RichText::new(format!("ViGEmBus Error: {err}"))
                                .color(egui::Color32::from_rgb(254, 205, 211)),
                        );
                    });
            }

            ui.add_space(8.0);

            // Connection Card
            Self::draw_card(ui, |ui| {
                ui.horizontal(|ui| {
                    ui.label(
                        egui::RichText::new("CONNECT FROM PHONE")
                            .strong()
                            .size(12.0)
                            .color(egui::Color32::from_rgb(148, 163, 184)),
                    );
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ui.small_button("Refresh IPs").clicked() {
                            self.ips = detect_local_ips();
                            self.selected_ip_idx = 0;
                        }
                        if let Some((msg, t)) = &self.copied_msg {
                            if t.elapsed().as_secs_f32() < 2.2 {
                                ui.label(
                                    egui::RichText::new(msg)
                                        .size(11.5)
                                        .color(egui::Color32::from_rgb(16, 185, 129)),
                                );
                            }
                        }
                    });
                });

                ui.add_space(4.0);
                let active_ip = self.current_ip().to_string();
                ui.horizontal(|ui| {
                    egui::Frame::none()
                        .fill(egui::Color32::from_rgb(8, 12, 20))
                        .stroke(egui::Stroke::new(1.0_f32, egui::Color32::from_rgb(35, 50, 76)))
                        .rounding(8.0_f32)
                        .inner_margin(egui::Margin::symmetric(12.0, 6.0))
                        .show(ui, |ui| {
                            ui.label(
                                egui::RichText::new(&active_ip)
                                    .monospace()
                                    .strong()
                                    .size(24.0)
                                    .color(egui::Color32::from_rgb(248, 250, 252)),
                            );
                        });
                    ui.add_space(4.0);
                    if ui.button("Copy IP").clicked() {
                        ctx.copy_text(active_ip.clone());
                        self.copied_msg = Some((format!("Copied {active_ip}"), Instant::now()));
                    }
                    let pwa_url = format!("http://{}:{}", active_ip, self.http_port);
                    if ui.button("Copy PWA URL").clicked() {
                        ctx.copy_text(pwa_url.clone());
                        self.copied_msg = Some(("Copied PWA URL".to_string(), Instant::now()));
                    }
                });

                if self.ips.len() > 1 {
                    ui.add_space(4.0);
                    ui.horizontal_wrapped(|ui| {
                        ui.label(
                            egui::RichText::new("Adapters:")
                                .size(11.5)
                                .color(egui::Color32::from_rgb(148, 163, 184)),
                        );
                        for (idx, ip) in self.ips.iter().enumerate() {
                            let lbl = if idx == 0 {
                                format!("{ip} (Primary)")
                            } else {
                                ip.clone()
                            };
                            if ui
                                .selectable_label(self.selected_ip_idx == idx, lbl)
                                .clicked()
                            {
                                self.selected_ip_idx = idx;
                            }
                        }
                    });
                }

                ui.add_space(6.0);
                ui.separator();
                ui.add_space(4.0);
                ui.horizontal(|ui| {
                    ui.label(
                        egui::RichText::new(format!(
                            "Native APK UDP: {} ({})",
                            self.udp_port,
                            if udp_bound { "LISTENING" } else { "OFFLINE" }
                        ))
                        .size(12.0)
                        .color(egui::Color32::from_rgb(203, 213, 225)),
                    );
                    ui.separator();
                    ui.label(
                        egui::RichText::new(format!(
                            "PWA HTTP/WS: {} ({})",
                            self.http_port,
                            if http_bound { "ACTIVE" } else { "OFFLINE" }
                        ))
                        .size(12.0)
                        .color(egui::Color32::from_rgb(203, 213, 225)),
                    );
                });
            });

            ui.add_space(8.0);

            // Live Link & Telemetry Card
            Self::draw_card(ui, |ui| {
                ui.horizontal(|ui| {
                    ui.label(
                        egui::RichText::new("LIVE LINK STATUS")
                            .strong()
                            .size(12.0)
                            .color(egui::Color32::from_rgb(148, 163, 184)),
                    );
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        let mode_name = match mode {
                            1 => "PS5 PAD",
                            2 => "RV MODE (WASD)",
                            3 => "FERNBUS SIM",
                            _ => "XINPUT / WHEEL",
                        };
                        ui.label(
                            egui::RichText::new(format!("MODE: {mode_name}  |  PKTS: {packets_rx}"))
                                .monospace()
                                .size(11.5)
                                .color(egui::Color32::from_rgb(56, 189, 248)),
                        );
                    });
                });
                ui.add_space(4.0);
                ui.horizontal(|ui| {
                    let (phone_txt, phone_col) = if udp_live {
                        (
                            format!("PHONE CONNECTED ({})", udp_peer.as_deref().unwrap_or("UDP")),
                            egui::Color32::from_rgb(16, 185, 129),
                        )
                    } else if ws_live {
                        (
                            format!("PWA CONNECTED ({} WS)", ws_clients),
                            egui::Color32::from_rgb(16, 185, 129),
                        )
                    } else {
                        (
                            "WAITING FOR PHONE (Enter IP above & tap CONNECT)".to_string(),
                            egui::Color32::from_rgb(245, 158, 11),
                        )
                    };
                    ui.colored_label(phone_col, egui::RichText::new(phone_txt).strong().size(13.0));
                });

                ui.add_space(2.0);
                let telem_txt = if gtav_live {
                    format!(
                        "GTA V Telemetry (:{}) — LIVE  |  {} km/h  •  Gear {}  •  RPM {:.0}%",
                        self.gtav_port,
                        gtav_speed_kmh,
                        gtav_gear,
                        gtav_rpm * 100.0
                    )
                } else {
                    format!("GTA V Telemetry (127.0.0.1:{}) — Listening", self.gtav_port)
                };
                ui.label(
                    egui::RichText::new(telem_txt)
                        .size(12.0)
                        .color(if gtav_live {
                            egui::Color32::from_rgb(56, 189, 248)
                        } else {
                            egui::Color32::from_rgb(148, 163, 184)
                        }),
                );
            });

            ui.add_space(8.0);

            // Live Controller Input Visualizer
            Self::draw_card(ui, |ui| {
                ui.label(
                    egui::RichText::new("LIVE CONTROLLER MONITOR")
                        .strong()
                        .size(12.0)
                        .color(egui::Color32::from_rgb(148, 163, 184)),
                );
                ui.add_space(6.0);
                Self::draw_bipolar_bar(ui, "STEER", lx);
                Self::draw_level_bar(ui, "GAS", gas, egui::Color32::from_rgb(16, 185, 129));
                Self::draw_level_bar(ui, "BRAKE", brake, egui::Color32::from_rgb(244, 63, 94));

                ui.add_space(4.0);
                ui.label(
                    egui::RichText::new(format!(
                        "L-Stick Y: {:+4.0}%   |   R-Stick: X {:+4.0}%  Y {:+4.0}%",
                        ly * 100.0,
                        rx * 100.0,
                        ry * 100.0
                    ))
                    .monospace()
                    .size(11.5)
                    .color(egui::Color32::from_rgb(148, 163, 184)),
                );

                ui.add_space(6.0);
                let btn_defs: [(&str, u16); 14] = [
                    ("A", 0),
                    ("B", 1),
                    ("X", 2),
                    ("Y", 3),
                    ("LB", 4),
                    ("RB", 5),
                    ("L3", 6),
                    ("R3", 7),
                    ("STRT", 8),
                    ("BACK", 9),
                    ("UP", 10),
                    ("DN", 11),
                    ("LT", 12),
                    ("RT", 13),
                ];
                ui.horizontal_wrapped(|ui| {
                    for (name, bit) in btn_defs {
                        let on = (buttons_mask & (1 << bit)) != 0;
                        let bg = if on {
                            egui::Color32::from_rgb(2, 132, 199)
                        } else {
                            egui::Color32::from_rgb(22, 31, 48)
                        };
                        let fg = if on {
                            egui::Color32::WHITE
                        } else {
                            egui::Color32::from_rgb(100, 116, 139)
                        };
                        egui::Frame::none()
                            .fill(bg)
                            .rounding(6.0)
                            .inner_margin(egui::Margin::symmetric(7.0, 3.0))
                            .show(ui, |ui| {
                                ui.label(egui::RichText::new(name).monospace().strong().size(11.0).color(fg));
                            });
                    }
                });
            });

            ui.add_space(8.0);

            // Footer actions
            ui.horizontal(|ui| {
                if ui.button("Test in Windows (joy.cpl)").clicked() {
                    Self::open_joy_cpl();
                }
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    ui.label(
                        egui::RichText::new("Closing X minimizes to System Tray")
                            .size(11.5)
                            .color(egui::Color32::from_rgb(100, 116, 139)),
                    );
                });
            });
        });
    }
}
