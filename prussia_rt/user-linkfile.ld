/* We need the linker to start executing code from _start to bring up the Rust runtime before Rust runs */
ENTRY(_start);
EXTERN(_start);

SECTIONS {
    /* The .text segment contains the executable machine code.
     * PS2 programs must load at 0x0010'0000 or higher, because the EE kernel reserves the first megabyte
     * of memory for internal use.
     */
    .text 0x00100000: {
        _ftext = .;
        *(.text .text.*);
        _etext = .;
    }

    /* The .data segment contains mutable globals initialised with a non-zero value. */
    .sdata ALIGN(128) : {
        *(.sdata .sdata.*);
    }
    
    .data ALIGN(128) : {
        *(.data .data.*);
    }

    /* The .rodata segment contains constant globals. */
    .rodata ALIGN(128) : {
        *(.rodata .rodata.*);
    }

    /* Global pointer for GP-relative small data (mirrors ps2sdk linkfile). */
    _gp = ALIGN(128) + 0x7ff0;

    /* The .bss segment contains mutable globals initialised with a zero value. */
    .sbss ALIGN(128) : {
        START_OF_BSS = .;
        *(.sbss .sbss.*);
    }
    
    .bss ALIGN(128) : {
        *(.bss .bss.*);
        END_OF_BSS = .;
    }

    PROVIDE(END_OF_RAM = 0x02000000);

    /* Main-thread stack at the top of RAM (absolute, not BSS-reserved):
       _start sets SP to _stack_top. 512 KiB stack ending at 31.5 MiB. */
    PROVIDE(_stack = 0x01F00000);
    PROVIDE(_stack_top = 0x01F80000);
}
