# Spec Delta: ee-rpc-server — V2

Status: proposed. Delta sobre V1 (`prussia_sif` hoy es solo cliente).

## Objective
Servers RPC sobre SIF corriendo en el EE (`sceSifRegisterRpc`,
`sceSifSetRpcQueue`, `sceSifRpcLoop`, `sceSifGetOtherData` lado EE),
equivalentes a la cara server de ps2sdk `ee/kernel/src/sifrpc.c`.
Desbloquea: callback de poweroff, callbacks SDR, y futuros servicios EE.

## Current Behavior
`prussia_sif::rpc` implementa cliente (`bind`/`call`/`call_async`) +
handler RDATA de transporte. No hay registro de servers EE: los `_request_bind`
/`_request_call` del EE (en `sifrpc.c` de ps2sdk) no están portados.

## New Behavior (módulo `prussia_sif::server`)
- `RpcServerData`/`RpcDataQueue` repr(C) con layouts de `sifrpc-common.h`.
- `register_rpc(queue, sid, handler, buffer)` + `set_rpc_queue(queue, thread)`
  + `rpc_loop(queue)` (hilo que atiende requests vía `GetNextRequest`/
  `ExecRequest` portados, con `GetOtherData` respondiendo desde EE).
- Handlers sys 9 (BIND) y 10 (CALL) activos solo cuando hay servers
  registrados; `_request_end`/`_request_rdata` ya existen en V1.
- API segura: `Server::register(sid, handler: FnMut(&mut [u8]) -> Vec<u8>-ish)`
  sin alloc obligatorio (buffers del llamador, como el `buf` de ps2sdk);
  el loop corre en un `prussia_kernel::thread` creado por el usuario o
  por `spawn_server_thread` si el binario activa feature `spawn`.

## Referencia ps2sdk
`ee/kernel/src/sifrpc.c` (mitad server: `_request_bind`, `_request_call`,
`sceSifRegisterRpc`, `sceSifRpcLoop`, `sceSifGetOtherData` EE),
`common/include/sifrpc-common.h`, uso en `ee/rpc/poweroff` (callback) y
`ee/rpc/sdr` (`sdr_cb.c`).

## Success Criteria
- [ ] Un módulo IOP de prueba (testmod C o Rust) bindea un sid servido
      desde el EE y hace un call round-trip verificado en PCSX2.
- [ ] `prussia_devices::poweroff` gana callback de botón de power
      registrado desde el EE (sample que imprime al presionarlo en PCSX2
      o documenta imposibilidad de inyectarlo).

## Out of Scope
- Servers con múltiples queues concurrentes más allá de 2 (empezar con 1).

## Open Questions
- ¿El loop corre en hilo creado por el usuario o se provee hilo propio
  con stack estático como hace `sdr_cb` en ps2sdk?
