//! Poweroff client (ps2sdk `poweroffInit` subset: bind + enable call).
//! The EE-side power-button callback thread from ps2sdk is not included;
//! [`Poweroff::shutdown`] exists for completeness but must never be
//! called unless actually shutting down.

use prussia_sif::rpc::Client;
use prussia_sif::{Result, SifError, E_RPC_BIND};

/// `PWROFF_IRX` service id.
pub const PWROFF_IRX: i32 = 0x9090900;
/// `PWROFF_SHUTDOWN`
pub const CMD_SHUTDOWN: i32 = 0x01;
/// `PWROFF_ENABLE_AUTO_SHUTOFF`
pub const CMD_ENABLE_AUTO_SHUTOFF: i32 = 0x02;

/// Poweroff client.
pub struct Poweroff {
    client: Option<Client>,
}

impl Poweroff {
    /// Bind and enable auto-shutdown handling with all-zero state
    /// (mirrors `poweroffInit`'s initial call).
    pub fn init() -> Result<Self> {
        prussia_sif::rpc::init()?;
        let mut client = None;
        for _ in 0..2000 {
            let c = Client::bind(PWROFF_IRX)?;
            if c.server_bound() {
                client = Some(c);
                break;
            }
        }
        let mut client = match client {
            Some(c) => c,
            None => return Err(SifError(E_RPC_BIND)),
        };
        let mut state = [0u8; 16];
        client.call(CMD_ENABLE_AUTO_SHUTOFF, &[], &mut state)?;
        Ok(Self {
            client: Some(client),
        })
    }

    /// Whether the poweroff server was found.
    pub fn bound(&self) -> bool {
        self.client.as_ref().map(|c| c.server_bound()).unwrap_or(false)
    }

    /// Request shutdown (`PWROFF_SHUTDOWN`). Destructive: powers the
    /// console/emulator off. Never call in samples.
    pub fn shutdown(&mut self) -> Result<()> {
        let client = self.client.as_mut().expect("Poweroff not initialised");
        client.call(CMD_SHUTDOWN, &[], &mut [])?;
        Ok(())
    }
}
