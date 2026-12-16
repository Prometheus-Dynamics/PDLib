//! Unified target parsing: IP, host:port, Orion URI, Unix socket, hostname,
//! board ID, or friendly resource name.

use std::net::{Ipv4Addr, Ipv6Addr};

/// Default Orion TCP port.
pub const DEFAULT_ORION_PORT: u16 = 9200;

/// Default local Orion Unix socket path on SystemCore / Linux boards.
pub const DEFAULT_LOCAL_SOCKET: &str = "/run/orion/orion.sock";

/// Parsed target specification for a device or pipeline.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub struct TargetSpec {
    /// Original user-provided string.
    pub raw: String,
    /// Explicit Orion endpoint address (`orion+tcp://...`, `unix:...`, `serial:...`),
    /// or `None` when the target should use the default mesh / local socket.
    pub endpoint: Option<String>,
    /// Optional resource / device selector within that endpoint (e.g. `"raze-front"`,
    /// `"helios-esp32-p4"`, `"systemcore"`, `"lemnos.imu0"`).
    pub selector: Option<String>,
}

impl TargetSpec {
    /// Parse any user identifier into an endpoint + optional resource selector.
    ///
    /// Accepted forms:
    /// - `"172.31.209.217"` -> `orion+tcp://172.31.209.217:9200`
    /// - `"172.31.209.217:9200"` -> `orion+tcp://172.31.209.217:9200`
    /// - `"orion+tcp://172.31.209.217:9200"` -> `orion+tcp://172.31.209.217:9200`
    /// - `"127.0.0.1:9210/esp32-p4"` -> endpoint `orion+tcp://127.0.0.1:9210`, selector `"esp32-p4"`
    /// - `"orion+tcp://127.0.0.1:9210/esp32-p4"` -> endpoint `orion+tcp://127.0.0.1:9210`, selector `"esp32-p4"`
    /// - `"orion+tcp://172.27.0.1/sensor-e5#<64-hex-key>"` -> controller passthrough `Address::Through`
    /// - `"orion+tcp://172.27.0.1/sensor-e5/lemnos.power"` -> passthrough endpoint `orion+tcp://172.27.0.1:9200/sensor-e5`, selector `"lemnos.power"`
    /// - `"raze-front.local"` -> `orion+tcp://raze-front.local:9200`
    /// - `"/run/orion/orion.sock"` or `"unix:/run/orion/orion.sock"` -> local socket
    /// - `"raze-front"`, `"raze-e5226d57"`, `"helios-raze-a317bcbee5226d57"`,
    ///   `"esp32-p4"`, `"systemcore"`, `"lemnos.imu0"` -> default mesh endpoint + selector
    #[must_use]
    pub fn parse(input: &str) -> Self {
        let trimmed = input.trim();
        if trimmed.is_empty() {
            return Self {
                raw: String::new(),
                endpoint: None,
                selector: None,
            };
        }

        // 1. Explicit unix socket path
        if trimmed.starts_with('/') || trimmed.starts_with("unix:") {
            let normalized = if trimmed.starts_with("unix:") {
                trimmed.to_owned()
            } else {
                format!("unix:{trimmed}")
            };
            return Self {
                raw: trimmed.to_owned(),
                endpoint: Some(normalized),
                selector: None,
            };
        }

        // 2. Explicit serial: URI
        if trimmed.starts_with("serial:") {
            return Self {
                raw: trimmed.to_owned(),
                endpoint: Some(trimmed.to_owned()),
                selector: None,
            };
        }

        // 3. Explicit orion+tcp:// URI:
        //    - Controller session passthrough (`Address::Through`):
        //      `orion+tcp://host[:port]/board#key` or `orion+tcp://host[:port]/board[#key]/selector`
        //    - Direct node with optional `/selector`:
        //      `orion+tcp://host[:port][#key][/selector]`
        if let Some(rest) = trimmed.strip_prefix("orion+tcp://") {
            if let Some((host_part, tail)) = rest.split_once('/') {
                if let Some((board_part, sel_part)) = tail.split_once('/') {
                    let board_part = board_part.trim();
                    let sel = sel_part.trim();
                    let endpoint = normalize_through_endpoint(host_part, board_part);
                    return Self {
                        raw: trimmed.to_owned(),
                        endpoint: Some(endpoint),
                        selector: (!sel.is_empty()).then(|| sel.to_owned()),
                    };
                }
                if !host_part.contains('#') && tail.contains('#') {
                    let endpoint = normalize_through_endpoint(host_part, tail.trim());
                    return Self {
                        raw: trimmed.to_owned(),
                        endpoint: Some(endpoint),
                        selector: None,
                    };
                }
                let sel = tail.trim();
                let endpoint = normalize_tcp_endpoint(host_part);
                return Self {
                    raw: trimmed.to_owned(),
                    endpoint: Some(endpoint),
                    selector: (!sel.is_empty()).then(|| sel.to_owned()),
                };
            }
            let endpoint = normalize_tcp_endpoint(rest);
            return Self {
                raw: trimmed.to_owned(),
                endpoint: Some(endpoint),
                selector: None,
            };
        }

        // 4. Bare IP / IP:port / [IPv6]:port / hostname.local (with optional /selector)
        let (head, selector) = split_host_and_selector(trimmed);
        if is_ip_or_host_port(head) || is_fqdn_hostname(head) {
            return Self {
                raw: trimmed.to_owned(),
                endpoint: Some(normalize_tcp_endpoint(head)),
                selector,
            };
        }

        // 5. Otherwise treat as a named board / resource ID on the default endpoint/mesh.
        Self {
            raw: trimmed.to_owned(),
            endpoint: None,
            selector: Some(trimmed.to_owned()),
        }
    }

    /// Construct an Orion controller session passthrough target (`Address::Through`):
    /// connects to `controller` (e.g. `"172.27.0.1"` or `"orion+tcp://172.27.0.1:9200"`)
    /// and passes the session end-to-end to `board` (e.g. `"raze-front"` or `"sensor-e5#<key>"`).
    #[must_use]
    pub fn through(controller: &str, board: &str) -> Self {
        let host = controller
            .trim()
            .strip_prefix("orion+tcp://")
            .unwrap_or(controller.trim());
        let endpoint = normalize_through_endpoint(host, board.trim());
        Self {
            raw: endpoint.clone(),
            endpoint: Some(endpoint),
            selector: None,
        }
    }

    /// Canonical key used for matching devices in sim & runtime tables (borrowed, zero-alloc).
    #[must_use]
    pub fn canonical_key_str(&self) -> &str {
        if let Some(ref sel) = self.selector {
            sel.as_str()
        } else if let Some(ref ep) = self.endpoint {
            ep.as_str()
        } else {
            self.raw.as_str()
        }
    }

    /// Canonical key used for matching devices in sim & runtime tables.
    #[must_use]
    pub fn canonical_key(&self) -> String {
        self.canonical_key_str().to_owned()
    }
}

fn split_host_and_selector(s: &str) -> (&str, Option<String>) {
    if let Some((host, sel)) = s.split_once('/') {
        let sel = sel.trim();
        let selector = if sel.is_empty() {
            None
        } else {
            Some(sel.to_owned())
        };
        (host, selector)
    } else {
        (s, None)
    }
}

fn normalize_tcp_endpoint(host_part: &str) -> String {
    let (host, key_suffix) = match host_part.split_once('#') {
        Some((h, k)) => (h, Some(k)),
        None => (host_part, None),
    };
    let has_port = host.rsplit_once(':').is_some_and(|(name, port)| {
        !name.ends_with(':') && !port.contains(']') && port.parse::<u16>().is_ok()
    });
    let with_port = if has_port {
        host.to_owned()
    } else if host.parse::<Ipv6Addr>().is_ok() {
        format!("[{host}]:{DEFAULT_ORION_PORT}")
    } else {
        format!("{host}:{DEFAULT_ORION_PORT}")
    };
    match key_suffix {
        Some(k) => format!("orion+tcp://{with_port}#{k}"),
        None => format!("orion+tcp://{with_port}"),
    }
}

fn normalize_through_endpoint(host_part: &str, board_and_key: &str) -> String {
    let base = normalize_tcp_endpoint(host_part);
    let board_trimmed = board_and_key.trim_matches('/');
    if board_trimmed.is_empty() {
        base
    } else {
        format!("{base}/{board_trimmed}")
    }
}

fn is_ip_or_host_port(s: &str) -> bool {
    let s = s.split('#').next().unwrap_or(s);
    if s.parse::<Ipv4Addr>().is_ok() || s.parse::<Ipv6Addr>().is_ok() {
        return true;
    }
    if let Some(rest) = s.strip_prefix('[')
        && let Some((ip, port_part)) = rest.split_once(']')
    {
        let ip_base = ip.split('%').next().unwrap_or(ip);
        if ip_base.parse::<Ipv6Addr>().is_ok() {
            return port_part.is_empty()
                || port_part
                    .strip_prefix(':')
                    .is_some_and(|p| p.parse::<u16>().is_ok());
        }
    }
    if let Some((host, port)) = s.rsplit_once(':')
        && !host.is_empty()
        && !host.contains(':')
        && port.parse::<u16>().is_ok()
    {
        return true;
    }
    false
}

fn is_fqdn_hostname(s: &str) -> bool {
    let lower = s.to_ascii_lowercase();
    lower.ends_with(".local")
        || lower.ends_with(".lan")
        || lower.ends_with(".home")
        || lower == "localhost"
}

/// Returns true if a resource/topic name matches a user selector (case-insensitive exact,
/// prefix, suffix, or substring match for friendly names like `"raze-front"`,
/// `"e5226d57"`, `"esp32-p4"`, or `"lemnos.imu0"`).
#[must_use]
pub fn selector_matches(selector: Option<&str>, candidate: &str) -> bool {
    let Some(sel) = selector else {
        return true;
    };
    if sel.is_empty() || sel == "*" {
        return true;
    }
    ascii_contains_ignore_case(candidate.as_bytes(), sel.as_bytes())
}

#[inline]
fn ascii_contains_ignore_case(haystack: &[u8], needle: &[u8]) -> bool {
    if needle.is_empty() {
        return true;
    }
    if needle.len() > haystack.len() {
        return false;
    }
    let first = needle[0].to_ascii_lowercase();
    let end = haystack.len() - needle.len();
    for i in 0..=end {
        if haystack[i].to_ascii_lowercase() == first
            && haystack[i..i + needle.len()].eq_ignore_ascii_case(needle)
        {
            return true;
        }
    }
    false
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_ip_host_uri_and_friendly_names() {
        let ip = TargetSpec::parse("172.31.209.217");
        assert_eq!(
            ip.endpoint.as_deref(),
            Some("orion+tcp://172.31.209.217:9200")
        );
        assert_eq!(ip.selector, None);

        let ip_port = TargetSpec::parse("127.0.0.1:9210/esp32-p4");
        assert_eq!(
            ip_port.endpoint.as_deref(),
            Some("orion+tcp://127.0.0.1:9210")
        );
        assert_eq!(ip_port.selector.as_deref(), Some("esp32-p4"));

        let mdns = TargetSpec::parse("raze-front.local");
        assert_eq!(
            mdns.endpoint.as_deref(),
            Some("orion+tcp://raze-front.local:9200")
        );
        assert_eq!(mdns.selector, None);

        let named = TargetSpec::parse("raze-e5226d57");
        assert_eq!(named.endpoint, None);
        assert_eq!(named.selector.as_deref(), Some("raze-e5226d57"));

        let lemnos = TargetSpec::parse("lemnos.imu0");
        assert_eq!(lemnos.endpoint, None);
        assert_eq!(lemnos.selector.as_deref(), Some("lemnos.imu0"));

        let sock = TargetSpec::parse("/run/orion/orion.sock");
        assert_eq!(sock.endpoint.as_deref(), Some("unix:/run/orion/orion.sock"));
    }

    #[test]
    fn parses_orion_controller_passthrough_through_addresses() {
        let key = "0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef";

        let through_key = TargetSpec::parse(&format!("orion+tcp://172.27.0.1/sensor-e5#{key}"));
        let ep1 = through_key.endpoint.as_deref().unwrap();
        assert_eq!(ep1, format!("orion+tcp://172.27.0.1:9200/sensor-e5#{key}"));
        assert_eq!(through_key.selector, None);
        assert!(matches!(
            ep1.parse::<orion::Address>(),
            Ok(orion::Address::Through { ref board, key: Some(_), .. }) if board == "sensor-e5"
        ));

        let through_sel = TargetSpec::parse("orion+tcp://172.27.0.1/raze-front/lemnos.power");
        let ep2 = through_sel.endpoint.as_deref().unwrap();
        assert_eq!(ep2, "orion+tcp://172.27.0.1:9200/raze-front");
        assert_eq!(through_sel.selector.as_deref(), Some("lemnos.power"));
        assert!(matches!(
            ep2.parse::<orion::Address>(),
            Ok(orion::Address::Through { ref board, key: None, .. }) if board == "raze-front"
        ));

        let helper = TargetSpec::through("172.27.0.1", "raze-front");
        let ep3 = helper.endpoint.as_deref().unwrap();
        assert_eq!(ep3, "orion+tcp://172.27.0.1:9200/raze-front");
        assert!(matches!(
            ep3.parse::<orion::Address>(),
            Ok(orion::Address::Through { ref board, .. }) if board == "raze-front"
        ));
    }
}
