//! netcnf sample: parses fabricated plain-format PS2 netcnf files
//! (root + interface) with `prussia_net::netcnf`, verifies the
//! decoded fields, and attempts to apply the static config to the
//! IOP stack (informational: needs ps2ips loaded + a real link).

#![no_std]
#![no_main]

use core::fmt::Write;

extern crate panic_halt;

use prussia_net::netcnf::{parse_ifc, parse_root, NetcnfError, NetcnfInterface};

const ROOT_FILE: &[u8] = b"# <Sony Computer Entertainment Inc.>\n\ninterface \"My LAN\" \"ifc0\" \"dev0\"\ninterface \"Backup\" \"ifc1\" \"dev1\"\n";

const IFC_FILE: &[u8] = b"# <Sony Computer Entertainment Inc.>\n\ntype 3\ndhcp 0\naddress \"192.168.1.50\"\nnetmask \"255.255.255.0\"\ngateway \"192.168.1.1\"\nwant.dns1 \"1.1.1.1\"\nwant.dns2 \"8.8.8.8\"\n";

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let mut out = prussia_debug::EEOut;
    let _ = writeln!(out, "[netcnf] start");
    let mut ok = true;

    let mut entries = [NetcnfInterface {
        display_name: prussia_net::netcnf::FixedName::EMPTY,
        attach_ifc: prussia_net::netcnf::FixedName::EMPTY,
        attach_dev: prussia_net::netcnf::FixedName::EMPTY,
    }; 4];
    match parse_root(ROOT_FILE, &mut entries) {
        Ok(count) => {
            let _ = writeln!(out, "[netcnf] root entries={}", count);
            ok &= count == 2
                && entries[0].display_name.as_str() == "My LAN"
                && entries[0].attach_ifc.as_str() == "ifc0"
                && entries[1].attach_dev.as_str() == "dev1";
        }
        Err(e) => {
            let _ = writeln!(out, "[netcnf] root parse failed: {}", e);
            ok = false;
        }
    }

    match parse_ifc(IFC_FILE) {
        Ok(cfg) => {
            let _ = writeln!(
                out,
                "[netcnf] dhcp={} addr={:?} mask={:?} gw={:?} dns1={:?} dns2={:?}",
                cfg.dhcp as u8, cfg.address, cfg.netmask, cfg.gateway, cfg.dns1, cfg.dns2
            );
            ok &= !cfg.dhcp;
            ok &= cfg.address.map(|a| a.to_host_bits() == 0xC0A8_0132).unwrap_or(false);
            ok &= cfg.gateway.map(|a| a.to_host_bits() == 0xC0A8_0101).unwrap_or(false);
            ok &= cfg.dns1.map(|a| a.to_host_bits() == 0x0101_0101).unwrap_or(false);
            ok &= cfg.dns2.map(|a| a.to_host_bits() == 0x0808_0808).unwrap_or(false);

            // Informational apply attempt (no stack loaded on PCSX2 -elf).
            match prussia_net::netcnf::apply(&cfg) {
                Ok(()) => {
                    let _ = writeln!(out, "[netcnf] apply ok");
                }
                Err(e) => {
                    let _ = writeln!(out, "[netcnf] apply result (informational): {}", e);
                }
            }
        }
        Err(e) => {
            let _ = writeln!(out, "[netcnf] ifc parse failed: {}", e);
            ok = false;
        }
    }

    // Negative: obfuscated/non-netcnf input must be rejected by magic.
    match parse_root(b"not a netcnf file at all........", &mut entries) {
        Err(NetcnfError::BadMagic) => {}
        other => {
            let _ = writeln!(out, "[netcnf] bad-magic NOT rejected: {:?}", other);
            ok = false;
        }
    }

    let _ = writeln!(out, "[netcnf] {}", if ok { "OK" } else { "FAIL" });
    prussia_kernel::exit(if ok { 0 } else { 1 });
}
