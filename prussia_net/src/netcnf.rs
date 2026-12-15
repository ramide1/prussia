//! EE-side reader for PS2 `netcnf` network-configuration files
//! (ps2sdk `iop/network/netcnf` file format, AFL 2.0 upstream).
//!
//! Supported format is upstream's *plain* (`f_no_decode`) layout:
//! a `# <Sony Computer Entertainment Inc.>` header line, then
//! `key value` lines (backslash-newline continuations supported).
//! The root file lists interfaces as
//! `interface "display" "ifc_file" "dev_file"`; the interface file
//! carries the attach options (`address`, `netmask`, `dhcp`,
//! `want.dns1`, …) from upstream's `g_options_attach_cnf` table.
//!
//! Sony's network utility writes XOR-shift-obfuscated files keyed
//! by the console ID; decoding those needs the secr console-ID key
//! and is **not** implemented (deferred — see todo.md V3.8).
//! [`parse_root`]/[`parse_ifc`] reject obfuscated input via the
//! magic check, exactly like upstream with `f_no_check_magic =
//! false`.
//!
//! This module is allocation-free (like the rest of the crate):
//! names are fixed-size byte arrays and file reading uses
//! caller-provided buffers.
//!
//! [`apply`] pushes a static configuration into the IOP stack
//! (`set_config` + `dns_setserver`). DHCP entries are rejected:
//! our stack has no DHCP client (documented deviation).

use crate::{IpInfo, Ipv4Addr};

/// Magic header every netcnf file starts with (upstream checks the
/// first 36 bytes).
pub const NETCNF_MAGIC: &[u8] = b"# <Sony Computer Entertainment Inc.>";
/// Maximum netcnf file size accepted by [`read_file_into`] callers
/// is the buffer they pass; this documents upstream's scale.
pub const MAX_NETCNF_BYTES: usize = 256 * 1024;
/// Scratch size for one logical line (upstream `lbuf` is 1024).
const LINE_CAP: usize = 1024;

/// Fixed-size name storage (no allocation).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FixedName {
    /// Bytes (valid UTF-8 expected; truncated at capacity).
    pub bytes: [u8; 128],
    /// Number of valid bytes.
    pub len: usize,
}

impl FixedName {
    /// Empty name.
    pub const EMPTY: Self = Self {
        bytes: [0; 128],
        len: 0,
    };
    /// The name as a string slice (empty when not valid UTF-8).
    pub fn as_str(&self) -> &str {
        core::str::from_utf8(&self.bytes[..self.len]).unwrap_or("")
    }
    fn from_slice(s: &[u8]) -> Self {
        let n = core::cmp::min(s.len(), 128);
        let mut out = Self::EMPTY;
        out.bytes[..n].copy_from_slice(&s[..n]);
        out.len = n;
        out
    }
}

/// One `interface` line of a root netcnf file.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct NetcnfInterface {
    /// Display name (`usr_name` for the entry).
    pub display_name: FixedName,
    /// Attached interface config filename.
    pub attach_ifc: FixedName,
    /// Attached device config filename.
    pub attach_dev: FixedName,
}

/// Interface parameters decoded from an attach (ifc) file.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct NetcnfIfcConfig {
    /// `dhcp` flag (1 = DHCP requested; unsupported by our stack).
    pub dhcp: bool,
    /// Static IPv4 address (`address`, else `want.ip_address`).
    pub address: Option<Ipv4Addr>,
    /// Netmask (`netmask`, else `want.ip_mask`).
    pub netmask: Option<Ipv4Addr>,
    /// Gateway (`gateway` key, when present).
    pub gateway: Option<Ipv4Addr>,
    /// Primary DNS (`want.dns1`, else `dns1_address`).
    pub dns1: Option<Ipv4Addr>,
    /// Secondary DNS (`want.dns2`, else `dns2_address`).
    pub dns2: Option<Ipv4Addr>,
}

/// netcnf parsing/apply errors.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum NetcnfError {
    /// Missing Sony magic header (obfuscated file or not netcnf).
    BadMagic,
    /// Malformed line (e.g. `interface` without 3 quoted args).
    BadLine,
    /// Required field missing (`address` for a static config).
    MissingField(&'static str),
    /// Invalid IPv4 dotted-quad value.
    BadAddress,
    /// DHCP-configured entry (our stack has no DHCP client).
    UnsupportedDhcp,
    /// File I/O failed.
    Io(crate::NetError),
    /// Applying to the IOP stack failed.
    Apply(crate::NetError),
}

impl core::fmt::Display for NetcnfError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::BadMagic => write!(f, "netcnf: bad magic header"),
            Self::BadLine => write!(f, "netcnf: malformed line"),
            Self::MissingField(k) => write!(f, "netcnf: missing field {}", k),
            Self::BadAddress => write!(f, "netcnf: invalid IPv4 address value"),
            Self::UnsupportedDhcp => write!(f, "netcnf: DHCP not supported by this stack"),
            Self::Io(e) => write!(f, "netcnf: io: {}", e),
            Self::Apply(e) => write!(f, "netcnf: apply: {}", e),
        }
    }
}

/// Result of a netcnf operation.
pub type Result<T> = core::result::Result<T, NetcnfError>;

fn check_magic(bytes: &[u8]) -> Result<()> {
    if bytes.len() < NETCNF_MAGIC.len() || &bytes[..NETCNF_MAGIC.len()] != NETCNF_MAGIC {
        return Err(NetcnfError::BadMagic);
    }
    Ok(())
}

/// Iterate logical lines (handling `\` continuations and `\r`
/// stripping like upstream) into a scratch buffer, invoking
/// `f` for each. Returns the callback's first error.
fn for_each_line<E>(bytes: &[u8], mut f: impl FnMut(&[u8]) -> core::result::Result<(), E>) -> core::result::Result<(), E> {
    let mut scratch = [0u8; LINE_CAP];
    let mut len = 0usize;
    let mut i = 0usize;
    while i < bytes.len() {
        let b = bytes[i];
        i += 1;
        if b == b'\n' {
            if len > 0 && scratch[len - 1] == b'\\' {
                len -= 1;
                continue;
            }
            f(&scratch[..len])?;
            len = 0;
        } else if b != b'\r' {
            if len < LINE_CAP {
                scratch[len] = b;
                len += 1;
            }
        }
    }
    if len > 0 {
        f(&scratch[..len])?;
    }
    Ok(())
}

/// Token ranges (start, end) of whitespace-separated tokens in a
/// line, honoring double quotes (quotes excluded from ranges).
fn tokenize(line: &[u8], toks: &mut [(usize, usize); 8]) -> usize {
    let mut n = 0usize;
    let mut i = 0usize;
    while i < line.len() && n < toks.len() {
        while i < line.len() && (line[i] as char).is_whitespace() {
            i += 1;
        }
        if i >= line.len() {
            break;
        }
        if line[i] == b'"' {
            i += 1;
            let start = i;
            while i < line.len() && line[i] != b'"' {
                i += 1;
            }
            toks[n] = (start, i);
            n += 1;
            if i < line.len() {
                i += 1; // closing quote
            }
        } else {
            let start = i;
            while i < line.len() && !(line[i] as char).is_whitespace() {
                i += 1;
            }
            toks[n] = (start, i);
            n += 1;
        }
    }
    n
}

fn tok_is(line: &[u8], tok: (usize, usize), s: &[u8]) -> bool {
    &line[tok.0..tok.1] == s
}

fn tok_str<'a>(line: &'a [u8], tok: (usize, usize)) -> &'a str {
    core::str::from_utf8(&line[tok.0..tok.1]).unwrap_or("")
}

/// Parse a root netcnf file into its interface entries (at most
/// `out.len()` collected; extras ignored like upstream's practical
/// limits for our consumer).
pub fn parse_root<'a>(bytes: &'a [u8], out: &mut [NetcnfInterface]) -> Result<usize> {
    check_magic(bytes)?;
    let mut count = 0usize;
    for_each_line::<NetcnfError>(bytes, |line| {
        let trimmed = trim(line);
        if trimmed.is_empty() || trimmed[0] == b'#' {
            return Ok(());
        }
        let mut toks = [(0usize, 0usize); 8];
        let n = tokenize(trimmed, &mut toks);
        if n >= 1 && tok_is(trimmed, toks[0], b"interface") {
            if n < 4 {
                return Err(NetcnfError::BadLine);
            }
            if count < out.len() {
                out[count] = NetcnfInterface {
                    display_name: FixedName::from_slice(&trimmed[toks[1].0..toks[1].1]),
                    attach_ifc: FixedName::from_slice(&trimmed[toks[2].0..toks[2].1]),
                    attach_dev: FixedName::from_slice(&trimmed[toks[3].0..toks[3].1]),
                };
                count += 1;
            }
        }
        Ok(())
    })?;
    Ok(count)
}

fn trim(line: &[u8]) -> &[u8] {
    let mut s = 0usize;
    let mut e = line.len();
    while s < e && (line[s] as char).is_whitespace() {
        s += 1;
    }
    while e > s && (line[e - 1] as char).is_whitespace() {
        e -= 1;
    }
    &line[s..e]
}

fn parse_ipv4(value: &str) -> Result<Ipv4Addr> {
    Ipv4Addr::parse(value.trim_matches('"')).ok_or(NetcnfError::BadAddress)
}

/// Parse an interface (attach) netcnf file.
pub fn parse_ifc(bytes: &[u8]) -> Result<NetcnfIfcConfig> {
    check_magic(bytes)?;
    let mut cfg = NetcnfIfcConfig::default();
    for_each_line::<NetcnfError>(bytes, |line| {
        let trimmed = trim(line);
        if trimmed.is_empty() || trimmed[0] == b'#' {
            return Ok(());
        }
        let mut toks = [(0usize, 0usize); 8];
        let n = tokenize(trimmed, &mut toks);
        if n < 2 {
            return Ok(());
        }
        let key = tok_str(trimmed, toks[0]);
        let val = tok_str(trimmed, toks[1]);
        match key {
            "dhcp" => cfg.dhcp = val == "1",
            "address" => cfg.address = Some(parse_ipv4(val)?),
            "want.ip_address" => {
                if cfg.address.is_none() {
                    cfg.address = Some(parse_ipv4(val)?);
                }
            }
            "netmask" => cfg.netmask = Some(parse_ipv4(val)?),
            "want.ip_mask" => {
                if cfg.netmask.is_none() {
                    cfg.netmask = Some(parse_ipv4(val)?);
                }
            }
            "gateway" => cfg.gateway = Some(parse_ipv4(val)?),
            "want.dns1" | "dns1_address" => {
                if cfg.dns1.is_none() {
                    cfg.dns1 = Some(parse_ipv4(val)?);
                }
            }
            "want.dns2" | "dns2_address" => {
                if cfg.dns2.is_none() {
                    cfg.dns2 = Some(parse_ipv4(val)?);
                }
            }
            _ => {}
        }
        Ok(())
    })?;
    Ok(cfg)
}

/// Read a netcnf file into a caller buffer; returns bytes read.
pub fn read_file_into(path: &str, buf: &mut [u8]) -> Result<usize> {
    let io = prussia_fileio::FileIo::init().map_err(|e| NetcnfError::Io(crate::NetError(e.0)))?;
    let mut file = io
        .open(path, prussia_fileio::O_RDONLY)
        .map_err(|e| NetcnfError::Io(crate::NetError(e.0)))?;
    let mut done = 0usize;
    while done < buf.len() {
        let n = file
            .read(&mut buf[done..])
            .map_err(|e| NetcnfError::Io(crate::NetError(e.0)))?;
        if n == 0 {
            break;
        }
        done += n;
    }
    Ok(done)
}

/// Load root + interface config for entry `index` from files into
/// caller buffers. Attach filenames without a device prefix
/// (`xx:`) resolve in the root file's directory (upstream
/// `do_handle_netcnf_dirname` behavior).
pub fn load_entry(
    root_path: &str,
    index: usize,
    root_buf: &mut [u8],
    ifc_buf: &mut [u8],
    entries_scratch: &mut [NetcnfInterface],
) -> Result<(NetcnfInterface, NetcnfIfcConfig)> {
    let root_len = read_file_into(root_path, root_buf)?;
    let count = parse_root(&root_buf[..root_len], entries_scratch)?;
    if index >= count {
        return Err(NetcnfError::MissingField("interface index"));
    }
    let entry = entries_scratch[index];
    // Resolve the ifc path into a fixed buffer.
    let mut path_buf = [0u8; 512];
    let mut plen = 0usize;
    let ifc_name = entry.attach_ifc.as_str();
    if !ifc_name.contains(':') {
        if let Some(slash) = root_path.rfind('/') {
            let dir = &root_path[..slash + 1];
            path_buf[..dir.len()].copy_from_slice(dir.as_bytes());
            plen = dir.len();
        }
    }
    let rest = ifc_name.as_bytes();
    let room = core::cmp::min(rest.len(), path_buf.len() - plen);
    path_buf[plen..plen + room].copy_from_slice(&rest[..room]);
    plen += room;
    let ifc_path = core::str::from_utf8(&path_buf[..plen]).map_err(|_| NetcnfError::BadLine)?;
    let ifc_len = read_file_into(ifc_path, ifc_buf)?;
    let cfg = parse_ifc(&ifc_buf[..ifc_len])?;
    Ok((entry, cfg))
}

/// Apply a parsed interface config to the IOP stack: static
/// `set_config` plus DNS servers via `dns_setserver` (slots 0/1).
pub fn apply(cfg: &NetcnfIfcConfig) -> Result<()> {
    if cfg.dhcp {
        return Err(NetcnfError::UnsupportedDhcp);
    }
    let address = cfg.address.ok_or(NetcnfError::MissingField("address"))?;
    let netmask = cfg.netmask.ok_or(NetcnfError::MissingField("netmask"))?;
    let gateway = cfg.gateway.unwrap_or(Ipv4Addr([0, 0, 0, 0]));
    let info = IpInfo::static_sm0(address, netmask, gateway);
    crate::set_config(&info).map_err(NetcnfError::Apply)?;
    if let Some(dns) = cfg.dns1 {
        crate::dns_setserver(0, dns).map_err(NetcnfError::Apply)?;
    }
    if let Some(dns) = cfg.dns2 {
        crate::dns_setserver(1, dns).map_err(NetcnfError::Apply)?;
    }
    Ok(())
}
