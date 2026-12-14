# Spec Delta: audio-complete — V2

Status: proposed. Delta sobre V1 (`prussia_sdr` init/trans/remote básico).
Depende de `SPEC-ee-rpc-server-v2` (callbacks) y de `sdrdrv` disponible
(módulo IOP de ps2sdk o el de `SPEC-iop-drivers-v2` Fase C).

## Objective
Completar el stack de audio EE: batch processing de voces, callbacks de
transferencia/IRQ, y los clientes de streaming `audsrv`/`ps2snd` que los
samples de sonido de ps2sdk usan sobre el mismo server SDR.

## Current Behavior
`remote()` rama default, `trans_to_iop`, set-param/switch/addr, key on/off.
Sin batch, sin callbacks, sin streaming.

## New Behavior
- `prussia_sdr::proc_batch(entries: &[SdrBatch], voice: u32) -> Vec<u32>`:
  rama `rSdProcBatch2`/`Ex2` de `sceSdRemote` (sbuff[1]=batch ptr,
  sbuff[2]=count, rets vía recvbuf) con `SdrBatch {func, entry, value}`
  de `libsd-common.h`; helpers `batch_set_param/set_switch/set_addr`
  tipados sobre esa primitiva.
- Callbacks (con `ee-rpc-server`): registro de handler EE para
  `SdrEECBData` (trans/IRQ) equivalente a `sdr_cb.c`: hilo RpcLoop EE,
  `set_trans_callback(fn)`, `set_irq_callback(fn)`.
- `prussia_audsrv` (nuevo crate o submódulo): cliente `audsrv`
  (`ee/rpc/audsrv`): init, set-format, play (buffer PCM→IOP por RPC/DMA),
  volume; y `ps2snd` (`ee/rpc/ps2snd`) si el sample de referencia lo usa
  en su lugar — decidir por el sample canónico de ps2sdk al implementar.

## Referencia ps2sdk
`ee/rpc/sdr/src/{sdr_main,sdr_cb}.c`, `common/include/{libsd-common,
libsdr-common}.h`, `ee/rpc/audsrv/{include,src}`, `ee/rpc/ps2snd/{include,src}`,
samples `ee/rpc/{sdr,audsrv,ps2snd}/samples` si existen.

## Success Criteria
- [ ] Batch de 3+ entradas (addr+param+switch) aplicado en una sola llamada
      y leído de vuelta con `get_param`-batch sin error (PCSX2, con sdrdrv
      cargado por nosotros o residente).
- [ ] Un tono PCM corto suena vía audsrv/ps2snd en PCSX2 (o, si el audio
      no es observable headless, init+play sin hang documentado).

## Out of Scope
- Decodificadores (MP3/ADPCM) — el usuario alimenta PCM/VAG ya decodificado.
- Reverb/effects avanzados más allá de `set_effect_*` vía remote genérico.

## Open Questions
- ¿audsrv o ps2snd como cliente de streaming canónico de la spec?
  (decidir contra el sample oficial más mantenido de ps2sdk).
