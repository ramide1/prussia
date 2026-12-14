# Spec: audio-sdr — V1

Status: proposed. Contrato global: `capability-map.md`.

## Objective
Reproducir audio hacia la SPU2 como cliente SIF sound: inicializar el subsistema,
transferir samples a SDRAM y disparar voces con volumen/pitch básicos.

## Referencia ps2sdk
`ee/rpc/sdr/include/libsdr.h` (API fina: init, transfer, voces) +
`common/include/{libsdr-common,libsd-common}.h` (structs de voz, comandos SIF
sound, registros SPU2 en `common/include/spu2_mmio_hwport.h`). Cliente
relacionado: `ee/rpc/audsrv`/`ps2snd` (V2, ver Out of Scope).

## Estado actual / gap
Nada: sin cliente SIF sound ni tipos de voz.

## API a implementar (crate nuevo `prussia_sdr`, cliente de `prussia_sif`)
- `Sdr::init()` (arranca módulo IOP sound si `sif-rpc`/`bootstrap` lo provee),
  `transfer(data, addr)` a SDRAM, `Voice::key_on/key_off`, volumen/pitch.
- Buffers de sample con ownership: no reutilizar hasta confirmar fin de transferencia (servicio async del IOP o `wait` equivalente).

## Success Criteria
- [ ] Sample en PCSX2: transfiere un sample corto generado (seno/silencio con
      marcador) y dispara una voz; criterio observable: sin error en init/transfer
      y, si PCSX2 expone audio, tono audible/documentable. Si el audio no es
      observable en el entorno, el criterio baja a "init+transfer+key_on sin
      hang" y queda registrado en la spec al implementar.
- [ ] Módulo IOP de sound ausente ⇒ `Err` tipado.

## Out of Scope
- `audsrv` (streaming), MP3/ADPCM decoders, mixing en el EE, `ps2snd` completo.

## Open Questions
- ¿El `.irx` sound necesario lo carga `iop-bootstrap` junto al de fileio o viene en la BIOS de PCSX2? (Plan)