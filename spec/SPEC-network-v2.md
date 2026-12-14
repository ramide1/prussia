# Spec Delta: network — V2

Status: proposed. Delta sobre V1. Depende de `SPEC-iop-drivers-v2` Fase D
(netman/smap/ps2ips IOP) y de `SPEC-ee-rpc-server-v2` no (es cliente puro).

## Objective
Cliente de red EE estilo ps2sdk `tcpip` (ps2ip): sockets BSD sobre RPC
al stack IOP (netman + ps2ips + smap), para que un homebrew pueda abrir
TCP/UDP igual que con el SDK C.

## Current Behavior
Sin red. `prussia_sif` puede bindear sids, pero no hay cliente tcpip ni
módulos de red IOP cargados en el flujo de samples.

## New Behavior (crate `prussia_net`)
- Bootstrap: carga de `netman.irx`, `ps2ips.irx` (o `tcpips`), `smap.irx`
  vía `exec_module_buffer` desde assets construidos con Docker (como
  padman/mcman en V1), con orden de dependencias documentado.
- Cliente `ps2ip`: bind al sid de tcpip, paquetes de comando/resultado
  según `ee/network/tcpip/src` + `common/include/ps2ip_rpc.h`,
  `tcpip.h`: `init`, `get_ipaddr`/`get_netmask`/`get_gateway`,
  `socket(AF_INET, SOCK_STREAM/DGRAM)`, `bind/listen/accept/connect`,
  `send/recv`, `close` — API Rust con `TcpStream`/`UdpSocket` propios
  (sin std): `read`/`write` delegan en el RPC.
- `netman`: `get_mac_address`, start/stop del stack si el header lo expone.

Fase 1 (mínima): init + direcciones + socket TCP connect/read/write contra
un server en la LAN/host de PCSX2.
Fase 2: server TCP (listen/accept) y UDP.

## Referencia ps2sdk
`ee/network/tcpip/{include,src,samples}`, `ee/network/netman/src`,
`common/include/{tcpip,ps2ip_rpc,netman,netman_rpc}.h`,
`iop/network/{netman,smap,ps2ips,tcpips}`.

## Success Criteria
- [ ] Sample Fase 1: TCP connect a un server eco en el host (IP por DHCP
      del emulador o fija de config) con ping-pong verificado en PCSX2.
- [ ] Si el entorno (NAT de PCSX2/SMAP emulado) no lo permite, queda
      documentado qué capa falla (bind/dhcp/link) con prints del server IOP.

## Boundaries (delta)
- Ask first: assets `.irx` de red commiteados (tamaño/provenance como en V1).
- Never: reimplementar el stack TCP/IP en el EE (va en IOP, como ps2sdk).

## Open Questions
- ¿SMAP emulado de PCSX2 alcanza para TCP real en `-elf`, o la Fase 1
  se verifica contra el server de eco vía TAP del host?
