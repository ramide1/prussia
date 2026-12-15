//! Hardware network baseline (ps2ips flavour): loads Rust dev9 + smap +
//! ps2ips on the slim's built-in Ethernet, binds the EE socket client,
//! shows the stack config (default static 192.168.0.80/24) and creates/
//! closes a UDP socket. A link/cable is not required for bind+socket,
//! but traffic needs a reachable LAN peer. Parks at the end.

#![no_std]
#![no_main]

extern crate panic_halt;

include!("hw_screen.inc");

#[no_mangle]
fn main() -> ! {
    prussia_rt::interrupts::enable();
    let _ = prussia_kernel::timers::init_system_time();
    let mut screen = Screen::new("PRUSSIA HW NET (PS2IPS)");

    let dev9_ok = load_irx(&mut screen, "dev9", include_bytes!("../../assets/dev9-rs.irx"));
    let smap_ok = load_irx(&mut screen, "smap", include_bytes!("../../assets/smap-rs.irx"));
    let ips_ok = load_irx(&mut screen, "ps2ips", include_bytes!("../../assets/ps2ips-rs.irx"));
    hw_delay_ms(500);

    let mut init_ok = false;
    let mut sock_ok = false;
    match prussia_net::init() {
        Ok(()) => {
            init_ok = true;
            screen.say("NET ps2ips init OK");
            match prussia_net::get_config("sm0") {
                Ok(info) => {
                    screen.sayf(format_args!(
                        "NET ip={} gw={} dhcp={}",
                        info.ip, info.gateway, info.dhcp_enabled
                    ));
                    screen.sayf(format_args!(
                        "NET mac {:02x}:{:02x}:{:02x}:{:02x}:{:02x}:{:02x}",
                        info.hw_addr[0],
                        info.hw_addr[1],
                        info.hw_addr[2],
                        info.hw_addr[3],
                        info.hw_addr[4],
                        info.hw_addr[5]
                    ));
                }
                Err(e) => screen.sayf(format_args!("NET GETCONFIG ERR {:?}", e)),
            }
            match prussia_net::socket(prussia_net::AF_INET, prussia_net::SOCK_DGRAM, 0) {
                Ok(fd) => {
                    sock_ok = true;
                    screen.sayf(format_args!("NET udp socket fd={}", fd));
                    let _ = prussia_net::close(fd);
                }
                Err(e) => screen.sayf(format_args!("NET SOCKET ERR {:?}", e)),
            }
        }
        Err(e) => screen.sayf(format_args!("NET INIT ERR {:?}", e)),
    }

    screen.sayf(format_args!(
        "SUMMARY loads dev9={} smap={} ps2ips={} init={} socket={}",
        dev9_ok as u8, smap_ok as u8, ips_ok as u8, init_ok as u8, sock_ok as u8
    ));
    screen.park();
}
