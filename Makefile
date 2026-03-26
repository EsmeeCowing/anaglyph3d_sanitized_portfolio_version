# Sample makefile for project
# Builds "myprogram.bin" from myprogram.c (edit PROGRAM to change)
# Additional source file(s) mymodule.c (edit SOURCES to change)
# Link against your libmango + reference libmango (edit LDLIBS, LDFLAGS to change)

PROGRAM = main.bin
SOURCES = $(PROGRAM:.bin=.c) mpu6050.c i2c.c twi_driver.c quat.c mesh.c anaglyph_3d.c wasd_keyboard.c wasd_ps2.c

all: $(PROGRAM)

# Flags for compile and link
ARCH 	= -march=rv64im -mabi=lp64 
ASFLAGS = $(ARCH)
CFLAGS = $(ARCH) -g -Og -I$(CS107E)/include $(warn) $(freestanding) -fno-omit-frame-pointer -fstack-protector-strong -fstrict-volatile-bitfields
LDFLAGS = -nostdlib -L$$CS107E/lib -T memmap.ld
LDLIBS = -lmango -lmango_gcc -lgcc

OBJECTS = $(addsuffix .o, $(basename $(SOURCES)))

# Rules and recipes for all build steps

# Extract raw binary from elf executable
%.bin: %.elf
	riscv64-unknown-elf-objcopy $< -O binary $@

# Link program executable from all common objects and student library
%.elf: $(OBJECTS)
	riscv64-unknown-elf-gcc $(ARCH) $(LDFLAGS) $^ $(LDLIBS) -o $@

# Compile C source to object file
%.o: %.c
	riscv64-unknown-elf-gcc $(CFLAGS) -c $< -o $@

# Assemble asm source to object file
%.o: %.s
	riscv64-unknown-elf-as $(ASFLAGS) $< -o $@

# Use target `fnname.list` to print disasembly for single named function
%.list: $(PROGRAM:.bin=.elf)
	riscv64-unknown-elf-objdump $(OBJDUMP_FLAGS) --disassemble=$* $<

# Build and run the application binary
run: $(PROGRAM)
	mango-run $<

# Remove all build products
clean:
	rm -f *.o *.bin *.elf *.list *~

# this rule will provide better error message when
# a source file cannot be found (missing, misnamed)
$(SOURCES):
	$(error cannot find source file `$@` needed for build)

libmymango.a:
	$(error cannot find libmymango.a Change to mylib directory, build it and copy here)

.PHONY: all clean run
.PRECIOUS: %.elf %.o

# disable built-in rules (they are not used)
.SUFFIXES:

export warn = -Wall -Wpointer-arith -Wwrite-strings -Werror \
              -Wno-error=unused-function -Wno-error=unused-variable \
              -fno-diagnostics-show-option
export freestanding = -ffreestanding -nostdinc \
                      -isystem $(shell riscv64-unknown-elf-gcc -print-file-name=include)
OBJDUMP_FLAGS = --no-show-raw-insn --no-addresses --disassembler-color=terminal --visualize-jumps=extended-color