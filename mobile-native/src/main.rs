use apexdrive_mobile::ApexMobileApp;

fn main() -> eframe::Result<()> {
    let options = eframe::NativeOptions {
        viewport: eframe::egui::ViewportBuilder::default().with_inner_size([920.0, 440.0]),
        ..Default::default()
    };
    eframe::run_native(
        "ApexDrive Native Client",
        options,
        Box::new(|_cc| Ok(Box::new(ApexMobileApp::default()))),
    )
}
