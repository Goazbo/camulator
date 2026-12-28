//! The little of HTTP/1.1 that is needed: one request per connection, answered
//! with "Connection: close". No keep-alive, no chunked encoding.

use std::io::{self, BufRead, BufReader, Read, Write};
use std::net::{Ipv4Addr, Ipv6Addr, Shutdown, TcpStream};
use std::time::{Duration, Instant};

const MAX_HEAD: u64 = 16 << 10;
const MAX_BODY: u64 = 256 << 20;
/// For the whole of the request line and headers.
const HEAD_TIME: Duration = Duration::from_secs(20);
/// For each read of a body and each write of a response.
const IDLE_TIME: Duration = Duration::from_secs(30);

pub(crate) struct Response {
    pub status: u16,
    pub headers: Vec<(&'static str, &'static str)>,
    pub body: Vec<u8>,
}

impl Response {
    pub fn new(status: u16, content_type: &'static str, body: Vec<u8>) -> Response {
        Response { status, headers: vec![("Content-Type", content_type)], body }
    }

    /// Without a body: 202 or 204.
    pub fn empty(status: u16) -> Response {
        Response { status, headers: vec![], body: vec![] }
    }

    pub fn json(status: u16, value: &serde_json::Value) -> Response {
        Response::new(status, "application/json", value.to_string().into_bytes())
    }
}

/// Why a request is refused.
pub(crate) struct Failure {
    pub status: u16,
    pub message: String,
    pub line: Option<u32>,
}

impl Failure {
    pub fn new(status: u16, message: impl Into<String>) -> Failure {
        Failure { status, message: message.into(), line: None }
    }

    pub fn response(&self) -> Response {
        let body = serde_json::json!({"message": self.message, "line": self.line});
        Response::json(self.status, &body)
    }
}

/// The request line and headers. The body is still in the stream.
pub(crate) struct Head {
    pub method: String,
    /// The path as sent, without the query.
    pub path: String,
    pub query: String,
    /// Names in lower case.
    headers: Vec<(String, String)>,
}

impl Head {
    /// The value of a header that is there exactly once.
    fn header(&self, name: &str) -> Result<Option<&str>, ()> {
        let mut values = self.headers.iter().filter(|(n, _)| n == name).map(|(_, v)| v.as_str());
        let first = values.next();
        match values.next() {
            None => Ok(first),
            Some(_) => Err(()),
        }
    }

    pub fn query(&self, name: &str) -> Option<&str> {
        let mut pairs = self.query.split('&').map(|pair| pair.split_once('=').unwrap_or((pair, "")));
        pairs.find(|&(n, _)| n == name).map(|(_, value)| value)
    }

    /// There is no login, so a website the user visits must not get in: the
    /// Host is an address or localhost (against DNS rebinding), and an Origin,
    /// which browsers send across sites, is our own.
    pub fn check_access(&self) -> Result<(), Failure> {
        let refused = |what| Failure::new(403, format!("refused: foreign {what} header"));
        let host = match self.header("host") {
            Ok(Some(host)) if is_local_host(host) => host,
            _ => return Err(refused("Host")),
        };
        match self.header("origin") {
            Ok(None) => Ok(()),
            Ok(Some(origin)) if origin.eq_ignore_ascii_case(&format!("http://{host}")) => Ok(()),
            _ => Err(refused("Origin")),
        }
    }
}

/// Is this Host header an IP address or localhost, with or without a port?
fn is_local_host(host: &str) -> bool {
    let (name_ok, port) = match host.strip_prefix('[') {
        Some(rest) => match rest.split_once(']') {
            Some((address, port)) => (address.parse::<Ipv6Addr>().is_ok(), port),
            None => return false,
        },
        None => {
            let (name, port) = host.split_at(host.find(':').unwrap_or(host.len()));
            let ok = name.eq_ignore_ascii_case("localhost") || name.parse::<Ipv4Addr>().is_ok();
            (ok, port)
        }
    };
    let port_ok = port.is_empty() || port.strip_prefix(':').is_some_and(|p| p.parse::<u16>().is_ok());
    name_ok && port_ok
}

/// Reads that all have to finish before one deadline, if there is one.
struct Timed {
    stream: TcpStream,
    deadline: Option<Instant>,
}

impl Read for Timed {
    fn read(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
        let left = match self.deadline {
            Some(deadline) => deadline.saturating_duration_since(Instant::now()),
            None => IDLE_TIME,
        };
        if left.is_zero() {
            return Err(io::ErrorKind::TimedOut.into());
        }
        self.stream.set_read_timeout(Some(left))?;
        self.stream.read(buffer)
    }
}

pub(crate) struct Connection {
    reader: BufReader<Timed>,
    /// Some of the request may still be unread.
    unread: bool,
}

impl Connection {
    pub fn new(stream: TcpStream) -> io::Result<Connection> {
        stream.set_write_timeout(Some(IDLE_TIME))?;
        let timed = Timed { stream, deadline: Some(Instant::now() + HEAD_TIME) };
        Ok(Connection { reader: BufReader::new(timed), unread: true })
    }

    pub fn stream(&mut self) -> &mut TcpStream {
        &mut self.reader.get_mut().stream
    }

    /// Reads the request line and the headers.
    pub fn head(&mut self) -> Result<Head, Failure> {
        let bad = || Failure::new(400, "not an HTTP request, or its headers are too long");
        let mut limited = (&mut self.reader).take(MAX_HEAD);
        let mut line = || -> Result<String, Failure> {
            let mut bytes = Vec::new();
            limited.read_until(b'\n', &mut bytes).map_err(|_| bad())?;
            if bytes.pop() != Some(b'\n') {
                return Err(bad());
            }
            if bytes.last() == Some(&b'\r') {
                bytes.pop();
            }
            Ok(String::from_utf8_lossy(&bytes).into_owned())
        };

        // "GET /path?query HTTP/1.1"
        let first = line()?;
        let mut words = first.split(' ');
        let (Some(method), Some(target), Some(version), None) =
            (words.next(), words.next(), words.next(), words.next())
        else {
            return Err(bad());
        };
        if !version.starts_with("HTTP/1.") || !target.starts_with('/') && target != "*" {
            return Err(bad());
        }
        let (path, query) = target.split_once('?').unwrap_or((target, ""));
        let mut head = Head {
            method: method.to_string(),
            path: path.to_string(),
            query: query.to_string(),
            headers: vec![],
        };
        // The headers, up to the empty line.
        loop {
            let text = line()?;
            if text.is_empty() {
                return Ok(head);
            }
            let (name, value) = text.split_once(':').ok_or_else(bad)?;
            head.headers.push((name.to_ascii_lowercase(), value.trim().to_string()));
        }
    }

    /// Reads the body that the headers announce.
    pub fn body(&mut self, head: &Head) -> Result<Vec<u8>, Failure> {
        let bad = |message: &str| Failure::new(400, message);
        if head.header("transfer-encoding") != Ok(None) {
            return Err(bad("chunked requests are not supported; send Content-Length"));
        }
        let length = match head.header("content-length") {
            Ok(None) => 0,
            Ok(Some(text)) => text.parse::<u64>().map_err(|_| bad("bad Content-Length"))?,
            Err(()) => return Err(bad("two Content-Length headers")),
        };
        if length > MAX_BODY {
            return Err(bad("the request body is too large"));
        }
        // Some clients wait to be asked for the body.
        let expect = head.header("expect").ok().flatten();
        if expect.is_some_and(|e| e.eq_ignore_ascii_case("100-continue")) {
            let _ = self.stream().write_all(b"HTTP/1.1 100 Continue\r\n\r\n");
        }
        // A large body may take long, as long as it keeps coming.
        self.reader.get_mut().deadline = None;
        // Grows as the bytes arrive: the announced length is not trusted.
        let mut body = Vec::new();
        let read = (&mut self.reader).take(length).read_to_end(&mut body);
        if read.is_err() || body.len() as u64 != length {
            return Err(bad("the request body ended early"));
        }
        self.unread = false;
        Ok(body)
    }

    /// Writes the response and closes. The client may be gone, which is its
    /// own business.
    pub fn answer(mut self, response: &Response) {
        let mut head = format!("HTTP/1.1 {} {}\r\n", response.status, reason(response.status));
        for (name, value) in &response.headers {
            head.push_str(&format!("{name}: {value}\r\n"));
        }
        if response.status != 204 {
            head.push_str(&format!("Content-Length: {}\r\n", response.body.len()));
        }
        head.push_str("Connection: close\r\n\r\n");
        let stream = self.stream();
        let written = stream
            .write_all(head.as_bytes())
            .and_then(|()| stream.write_all(&response.body));
        // Closing with input unread resets the connection, and the client may
        // lose the answer: take in the rest first, for a little while.
        if written.is_ok() && self.unread && self.stream().shutdown(Shutdown::Write).is_ok() {
            self.reader.get_mut().deadline = Some(Instant::now() + Duration::from_secs(2));
            let _ = io::copy(&mut (&mut self.reader).take(MAX_BODY), &mut io::sink());
        }
    }
}

fn reason(status: u16) -> &'static str {
    match status {
        200 => "OK",
        202 => "Accepted",
        204 => "No Content",
        400 => "Bad Request",
        403 => "Forbidden",
        404 => "Not Found",
        405 => "Method Not Allowed",
        409 => "Conflict",
        _ => "Internal Server Error",
    }
}
