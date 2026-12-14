/* IOP module linkfile for Rust-built IRX modules.
 *
 * Layout follows the structure of ps2sdk's `iop/startup/src/linkfile`
 * (Academic Free License 2.0, ps2dev): module image base 0x0400000,
 * .text/.rodata, then data at the same page offset in the next 0x40000
 * block, `_gp` before the small-data sections, and the relocation
 * sections kept so `srxfixup` can rebuild them into IRX form.
 * Written for GNU ld (`-dc -r` relocatable partial link). */

OUTPUT_FORMAT("elf32-littlemips", "elf32-bigmips", "elf32-littlemips")
OUTPUT_ARCH(mips)
ENTRY(_start)

SECTIONS
{
  . = 0x0400000;
  .text ALIGN(16) : SUBALIGN(16)
  {
    *(.text)
    *(.text.*)
    *(.stub)
  }
  .rodata ALIGN(16) : SUBALIGN(16)
  {
    *(.rodata)
    *(.rodata.*)
  }
  /* Data segment: same offset within the next 0x40000 block (as ps2sdk). */
  . = ALIGN(0x40000) + (. & (0x40000 - 1));
  .data ALIGN(16) : SUBALIGN(16)
  {
    *(.data)
    *(.data.*)
  }
  PROVIDE(_gp = ALIGN(16) + 0x7ff0);
  .got : { *(.got.plt) *(.got) }
  .sdata : { *(.sdata) *(.sdata.*) }
  .sbss : { *(.sbss) *(.sbss.*) *(.scommon) }
  .bss ALIGN(16) : SUBALIGN(16)
  {
    *(.bss)
    *(.bss.*)
    *(COMMON)
  }

  /* Relocation sections: kept verbatim for srxfixup to consume. */
  .rel.text : { *(.rel.text) *(.rel.gnu.linkonce.t*) }
  .rela.text : { *(.rela.text) *(.rela.gnu.linkonce.t*) }
  .rel.data : { *(.rel.data) *(.rel.gnu.linkonce.d*) }
  .rela.data : { *(.rela.data) *(.rela.gnu.linkonce.d*) }
  .rel.rodata : { *(.rel.rodata) *(.rel.gnu.linkonce.r*) }
  .rela.rodata : { *(.rela.rodata) *(.rela.gnu.linkonce.r*) }
  .rel.got : { *(.rel.got) }
  .rela.got : { *(.rela.got) }
  .rel.sdata : { *(.rel.sdata) }
  .rela.sdata : { *(.rela.sdata) }
  .rel.sbss : { *(.rel.sbss) }
  .rela.sbss : { *(.rela.sbss) }
  .rel.bss : { *(.rel.bss) }
  .rela.bss : { *(.rela.bss) }

  /DISCARD/ : { *(.MIPS.abiflags) *(.mips_abiflags) }
}
