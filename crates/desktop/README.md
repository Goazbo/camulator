The web UI as a desktop app: a window with the webview of the system, and the
server in the same process.

It is not part of the workspace, because it needs Rust 1.85 and the webview
libraries, and the rest of camulator needs neither.

    cargo build --release --manifest-path crates/desktop/Cargo.toml

Linux needs libwebkit2gtk-4.1-dev to build and libwebkit2gtk-4.1-0 to run.
Windows needs WebView2, which comes with Windows 11. macOS needs nothing more.

.github/workflows/build.yml builds it for all three.
