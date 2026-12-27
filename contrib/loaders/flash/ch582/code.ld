ENTRY(start)
SECTIONS {
	. = 0x20005000;
	.text : { KEEP(*(.entry)) *(.text*) *(.rodata*) }
	.unexpected : { *(.data*) *(.sdata*) *(.bss*) *(.sbss*) }
	ASSERT(SIZEOF(.unexpected) == 0, "Loader must be self-contained")
	ASSERT(SIZEOF(.text) <= 704, "Loader overlaps stack")
}
