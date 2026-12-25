//! HTTP API, also serves the web UI files.
//!
//! One job in memory. JSON unless noted. Errors: {"message", "line"}.
//! Only one simulate or optimize runs at a time; a second gets 409.
//! Changing the job discards its results.

// Remove once the bodies are implemented.
#![allow(unused_variables)]

use camulator::geom::Result;

#[derive(Clone, Debug, PartialEq)]
pub struct ServerConfig {
    pub address: std::net::SocketAddr,
    pub data_dir: std::path::PathBuf,
}

/// Returns the real address, so port 0 picks a free one.
pub fn start(config: ServerConfig) -> Result<std::net::SocketAddr> {
    todo!()
}
