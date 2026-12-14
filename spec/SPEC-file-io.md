# Spec: file-io — V1

Status: proposed. Contrato global: `capability-map.md`.

## Objective
APIs de archivo EE (estilo `fio*` de ps2sdk) implementadas como cliente RPC del
driver IOP `fileio`, ya que en la PS2 todo acceso a archivos pasa por el IOP.

## Referencia ps2sdk
`ee/kernel/include/fileio.h`: `fioInit/Exit`, `fioOpen/Close/Read/Write/Lseek`,
`fioMkdir/Rmdir/Remove/Format`, `fioPutc/Getc/Gets`, `fioSync`, `fioIoctl`,
`fioDopen/Dclose/Dread`, `fioGetstat/Chstat` (+ structs `io_stat_t`,
`io_dirent_t` en `common/include/fileio-common.h`, `iox_stat.h`, `errno.h`).
Lado IOP: `ee/rpc/filexio` para la variante extendida (V2 si no entra).

## Estado actual / gap
Nada: no hay filesystem, ni cliente fileio, ni tipos `io_stat`.

## API a implementar (crate nuevo `prussia_fileio`, cliente de `prussia_sif`)
- `File::open/create`, `Read/Write/Seek` (tipos propios, sin `std::fs`), `close` al soltar.
- Directorios: `read_dir`, `metadata`/`getstat`, `create_dir`, `remove_dir`, `remove_file`.
- Errores: mapear códigos negativos del IOP a un `io::Error` propio con el código EE crudo preservado.
- Requiere que el `.irx` de fileio del IOP esté cargado (`iop-bootstrap`); `init/exit` explícitos si `fioInit` los pide.

## Success Criteria
- [ ] Sample en PCSX2: escribir un archivo en `host:` (o memcard si host no aplica en PCSX2), cerrarlo, reabrirlo, leerlo y verificar contenido + `getstat`.
- [ ] Abrir path inexistente devuelve `Err`, no crash.

## Out of Scope
- `fileXio` extendido, `fioFormat`, drivers IOP (vfat/bdmfs/netfs) propios, caché en el EE.

## Open Questions
- Device raíz en PCSX2 para el sample: ¿`host:` siempre disponible? (Plan)
