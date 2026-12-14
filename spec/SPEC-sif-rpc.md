# Spec: sif-rpc — V1

Status: proposed. Contrato global: `capability-map.md`.

## Objective
Cliente SIF RPC desde el EE: bindear un módulo IOP por service-id y hacerle
llamadas RPC síncronas (send/recv buffers), que es la base de `file-io`,
`input-pad`, `devices-rpc` y `audio-sdr`.

## Referencia ps2sdk
`common/include/sifrpc-common.h` (`sceSifBindRpc`, `sceSifCallRpc`,
`sceSifSetRpcQueue`, …; alias `SifBindRpc/SifCallRpc` en `ee/kernel/include/
sifrpc.h`), `sifcmd.h` (comandos SIF), `sifdma.h` (DMA SIF0/1), `sif*-common.h`.
Implementación C bajo `ee/kernel/src/` (kernel) — referencia de comportamiento.

## Estado actual / gap
`prussia_dma` mueve datos por canales SIF0/1/2 como DMA genérico, pero no hay
protocolo RPC (colas, header, números de función) ni cliente.

## API a implementar (crate nuevo `prussia_sif`)
- `Client::bind(service_id, mode) -> Result<Client>` y
  `call(rpc_number, send: &[u8], mode) -> Result<&[u8]>` sobre `sceSifBindRpc/
  CallRpc`; modo sync fijo en V1 (async = deferred, ver abajo).
- Buffers de send/recv con ownership clara (sin aliasing: el DMA no debe tocar
  el buffer tras `call` salvo el de respuesta — mismo criterio que `prussia_dma`).
- Cola RPC (`sceSifSetRpcQueue`) si el bind lo requiere; server-side RPC queda
  fuera de V1 (los módulos IOP existentes ya son servers).

## Success Criteria
- [ ] Sample en PCSX2: bind + call contra un módulo IOP ya existente (cargado por
      `iop-bootstrap`, p.ej. el de poweroff o un módulo de prueba de ps2sdk) y
      respuesta impresa por `debug-console`.
- [ ] Errores del IOP (bind rechazado, rpc desconocido) devuelven `Err` tipado, no cuelgan.

## Out of Scope
- RPC server-side en EE, modo async/select, SIFCMD completo más allá de lo que pidan los clientes V1.

## Open Questions
- ¿Buffer de respuesta prestado del llamador o devuelto por el crate? (Plan; preferencia: prestado, cero alloc obligatorio)
