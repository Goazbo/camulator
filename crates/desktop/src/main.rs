//! The web UI in a window of its own, with the server in the same process.
//! The webview is the one of the system: WebKit on Linux and macOS, WebView2
//! on Windows.
#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

use std::path::{Path, PathBuf};

use camulator_server::ServerConfig;
use tao::dpi::LogicalSize;
use tao::event::{Event, WindowEvent};
use tao::event_loop::{ControlFlow, EventLoop};
use tao::window::{Window, WindowBuilder};
use wry::{NewWindowResponse, WebView, WebViewBuilder};

type Outcome<T> = Result<T, Box<dyn std::error::Error>>;

fn main() {
    if let Err(error) = run() {
        eprintln!("error: {error}");
        system::show_error(&error.to_string());
        std::process::exit(1);
    }
}

fn run() -> Outcome<()> {
    // WebKit shows an empty window with the NVIDIA driver otherwise.
    const SLOW_PATH: &str = "WEBKIT_DISABLE_DMABUF_RENDERER";
    if Path::new("/proc/driver/nvidia/version").exists() && std::env::var_os(SLOW_PATH).is_none() {
        std::env::set_var(SLOW_PATH, "1");
    }

    // The server, on a port of this machine that is free.
    let data_dir = camulator_server::data_dir()?;
    let any_port: std::net::SocketAddr = ([127, 0, 0, 1], 0).into();
    let address = camulator_server::start(ServerConfig { address: any_port, data_dir })?;
    let home = format!("http://{address}/");


    // A window that shows its page.
    let event_loop = EventLoop::new();
    let window = WindowBuilder::new()
        .with_title("camulator")
        .with_inner_size(LogicalSize::new(1400.0, 900.0))
        .build(&event_loop)?;
    let page = home.clone();
    let builder = WebViewBuilder::new()
        .with_url(&home)
        // Only our own page: the window has no way back from another.
        .with_navigation_handler(move |url| url.starts_with(&page) || url.starts_with("blob:"))
        .with_new_window_req_handler(|_, _| NewWindowResponse::Deny)
        .with_download_started_handler(|_, path| choose_file(path))
        .with_download_completed_handler(|_, _, saved| {
            if !saved {
                system::show_error("The file could not be saved.");
            }
        });
    let webview = system::attach(builder, &window)?;


    event_loop.run(move |event, _, control_flow| {
        // Both live as long as the loop.
        let _ = (&window, &webview);
        *control_flow = ControlFlow::Wait;
        if let Event::WindowEvent { event: WindowEvent::CloseRequested, .. } = event {
            *control_flow = ControlFlow::Exit;
        }
    })
}

/// Asks where to save. `path` comes with the name the page suggests.
fn choose_file(path: &mut PathBuf) -> bool {
    let name = path.file_name().unwrap_or_default().to_string_lossy();
    match system::ask_where_to_save(&name) {
        Some(chosen) => {
            *path = chosen;
            true
        }
        None => false,
    }
}

// What differs between the systems: how the page gets into the window, and the
// two dialogs.

/// GTK itself: rfd runs GTK on a thread of its own, which waits for ours.
#[cfg(target_os = "linux")]
mod system {
    use super::*;
    use gtk::prelude::*;
    use tao::platform::unix::WindowExtUnix;
    use wry::WebViewBuilderExtUnix;

    pub fn attach(builder: WebViewBuilder, window: &Window) -> Outcome<WebView> {
        let area = window.default_vbox().ok_or("the window has no content area")?;
        Ok(builder.build_gtk(area)?)
    }

    pub fn ask_where_to_save(name: &str) -> Option<PathBuf> {
        let action = gtk::FileChooserAction::Save;
        let dialog = gtk::FileChooserNative::new(None, gtk::Window::NONE, action, None, None);
        dialog.set_do_overwrite_confirmation(true);
        dialog.set_current_name(name);
        let accepted = dialog.run() == gtk::ResponseType::Accept;
        accepted.then(|| dialog.filename()).flatten()
    }

    pub fn show_error(text: &str) {
        if gtk::init().is_err() {
            return;
        }
        let (kind, buttons) = (gtk::MessageType::Error, gtk::ButtonsType::Close);
        let flags = gtk::DialogFlags::MODAL;
        gtk::MessageDialog::new(gtk::Window::NONE, flags, kind, buttons, text).run();
    }
}

#[cfg(not(target_os = "linux"))]
mod system {
    use super::*;

    pub fn attach(builder: WebViewBuilder, window: &Window) -> Outcome<WebView> {
        Ok(builder.build(window)?)
    }

    pub fn ask_where_to_save(name: &str) -> Option<PathBuf> {
        rfd::FileDialog::new().set_file_name(name).save_file()
    }

    pub fn show_error(text: &str) {
        rfd::MessageDialog::new()
            .set_level(rfd::MessageLevel::Error)
            .set_title("camulator")
            .set_description(text)
            .show();
    }
}
