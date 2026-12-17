#!/bin/sh
# SPDX-License-Identifier: Apache-2.0
# build-ekern.sh -- build the AArch64 FULL kernel image (arm64 "Image"): the EKA2 kernel, flexible memory model and
# SMP nanokernel from unmodified 2010 source (compiled by ekern-census.sh, which also builds our backend and the
# platform layer), plus the boot stub + bootstrap, the static variant and the board. Runs in the build image (`neo kernel`, NeoSymbian/build).
# Env: BOARD = a board under baseport/arm64 (<BOARD>_variant: qemu = default, bonito), KHS = the kernel tree
#      (default: this checkout), OUT = output dir,
#      USERSIDE = 1 (default: the 2010 user side from the NeoSymbian/build volume mounted at S2010, see
#      build-userrom.sh) | 0 (kernel only: boot/a32test.S is the secondary),
#      DTB = the board's device tree blob where its boot image needs one (bonito: the phone's own, also taken
#      from BONITO_DTB; never commit it). The board's own options are in its variant.conf.
#      TEL_DIAGNOSTICS=1 enables synthetic detection commands in the existing modem monitor (default off).
set -eu
HERE=$(cd "$(dirname "$0")/.." && pwd)
. "$HERE/tools/paths.sh"
# DISK_C=1|2: C: on the phone's storage (eMMC or UFS); EMMC_C is its old name, still accepted
DISK_C=${DISK_C:-${EMMC_C:-}}
OUT=${OUT:-$HERE/../../out/ekern-$BOARD}
BASE=$KERNEL_BASE
X=${CROSS:-aarch64-linux-gnu-}
BDEF=$BOOT_DEFS
mkdir -p "$OUT/img"; rm -f "$OUT"/img/*

# 1. kernel + memory model + nanokernel + our backend + platform layer: the census build, which must be complete
OUT="$OUT/census" KHS="$KHS" LINK=1 sh "$HERE/tools/ekern-census.sh" > "$OUT/census.log" 2>&1
grep -E "^=== |^FAIL|^PATCH NOT APPLIED|^ld -r FAILED" "$OUT/census.log"
grep -q "^=== ekern census .*: [0-9]* OK, 0 FAIL ===" "$OUT/census.log" || { echo "census: kernel TUs failed"; exit 1; }
! grep -qE "^FAIL|^PATCH NOT APPLIED|^ld -r FAILED" "$OUT/census.log" || exit 1

# 2. boot stub, bootstrap, variant, board: kernel-side TUs take the census flags
ARCH="-mabi=ilp32 -march=armv8.2-a -mno-outline-atomics"
CFLAGS="$ARCH -ffreestanding -fno-pic -fno-stack-protector -nostdinc -mgeneral-regs-only -fno-exceptions -fno-rtti -O2"
EKXX="${X}g++-14 $CFLAGS -std=gnu++03 -fno-lifetime-dse -fno-strict-aliasing -fno-delete-null-pointer-checks -fpermissive -w"
DEFS="-D__GCC32__ -D__EPOC32__ -D__SYMBIAN32__ -D__KERNEL_MODE__ -D__IN_KERNEL__ -D_UNICODE -D__SMP__ \
      -D__MEMMODEL_FLEXIBLE__ -DMM_FLEXIBLE -D__CPU_ARMV7"
[ "${TEL_DIAGNOSTICS:-0}" != 1 ] || DEFS="$DEFS -DTEL_DIAGNOSTICS=1"
[ "${PLATSEC_DIAG:-0}" != 1 ] || DEFS="$DEFS -DNEO_PLATSEC_DIAG=1"
C=$OUT/census
FLX=$EKA/memmodel/epoc/flexible
INCS="$INC64 \
      -I $EKA/include/nkernsmp -I $EKA/include -I $EKA/include/kernel -I $EKA/include/kernel/arm \
      -I $EKA/include/memmodel/epoc -I $EKA/include/memmodel/epoc/flexible -I $EKA/include/memmodel/epoc/flexible/arm \
      -I $FLX -I $FLX/mmu -I $FLX/mmu/arm -I $EKA/include/memmodel/epoc/mmubase -I $EKA/memmodel/epoc/mmubase \
      -I $EKA/memmodel/epoc -I $EKA/klib -I $EKA/common -I $KHS/halservices/hal/inc -I $C/kinc -I $C/kinc/kernel -I $BSP/common/inc -I $ASSPDIR"
PLAIN="${X}g++-14 $CFLAGS -std=gnu++17 -Wall -Wno-unused -I $EKA/include/kernel/arm64 -I $EKA/include/nkernsmp/arm64"
AS="${X}gcc-14 $ARCH -c"
I=$OUT/img
# the bootstrap runs with the MMU off: no unaligned accesses, and no calls a loop could turn into memset/memcpy
$EKXX $DEFS $INCS $PRE $BDEF -mstrict-align -fno-tree-loop-distribute-patterns -c "$K64/a64boot.cpp" -o "$I/a64boot.o"
# build info (boot log "[neo] kernel ...", HAL ENeoHalBuildInfo): this tree's commit (+dirty), the build time, the board
KREV=$(git -c safe.directory='*' -C "$HERE" rev-parse --short HEAD 2>/dev/null) || KREV=unknown
[ "$KREV" = unknown ] || git -c safe.directory='*' -C "$HERE" diff --quiet HEAD -- 2>/dev/null || KREV="$KREV+dirty"
NEO_BUILD="kernel $KREV $(date -u +%Y-%m-%dT%H:%MZ) $BOARD"
$EKXX $DEFS $INCS $PRE "-DNEO_BUILD_KERNEL=\"$NEO_BUILD\"" -c "$BSP/common/specific/a64_variant.cpp" -o "$I/a64_variant.o"
# the local-media stack as built-in extensions (a64_media.cpp): the unmodified ELOCD and internal RAM drive, entry
# points renamed (each is its own DLL in a real ROM)
MED="-I $EKA/drivers/locmedia -I $EKA/drivers/locmedia/traces -I $EKA/include/drivers -I $BSP/common/inc"
$EKXX $DEFS $INCS $MED $PRE -DInitExtension=InitExtension_locmedia -DKernelModuleEntry=KernelModuleEntry_locmedia \
	-DCreateLogicalDevice=CreateLogicalDevice_locmedia -c "$EKA/drivers/locmedia/locmedia.cpp" -o "$I/locmedia.o"
$EKXX $DEFS $INCS $MED $PRE -c "$EKA/drivers/locmedia/dmasupport.cpp" -o "$I/dmasupport.o"
$EKXX $DEFS $INCS $MED $PRE -DInitExtension=InitExtension_medint -DKernelModuleEntry=KernelModuleEntry_medint \
	-DCreatePhysicalDevice=CreatePhysicalDevice_medint -c "$EKA/drivers/medint/iram.cpp" -o "$I/iram.o"
$EKXX $DEFS $INCS $MED $PRE -DInitExtension=InitExtension_medblk -DKernelModuleEntry=KernelModuleEntry_medblk \
	-DCreatePhysicalDevice=CreatePhysicalDevice_medblk -c "$BSP/common/specific/a64_medblk.cpp" -o "$I/a64_medblk.o"
$EKXX $DEFS $INCS $MED $PRE -DInitExtension=InitExtension_medrofs -DKernelModuleEntry=KernelModuleEntry_medrofs \
	-DCreatePhysicalDevice=CreatePhysicalDevice_medrofs ${ROFS_INSTALL:+-DA64_ROFS_INSTALL} \
	${ROFS_SLOT:+"-DA64_ROFS_SLOT=\"system_$ROFS_SLOT\""} \
	-c "$BSP/common/specific/a64_medrofs.cpp" -o "$I/a64_medrofs.o"
$EKXX $DEFS $INCS $MED $PRE -DInitExtension=InitExtension_medverity -DKernelModuleEntry=KernelModuleEntry_medverity \
	-DCreatePhysicalDevice=CreatePhysicalDevice_medverity -I "$EKA/include/kernel" \
	-c "$BSP/common/specific/a64_medverity.cpp" -o "$I/a64_medverity.o"
$AS -march=armv8.2-a+sha2 "$BSP/common/specific/a64_sha256.S" -o "$I/a64_sha256.o"	# FS5a: the CPU's SHA-256
$EKXX $DEFS $INCS $PRE -c "$BSP/common/specific/a64_blk.cpp" -o "$I/a64_blk.o"
$EKXX $DEFS $INCS $MED $PRE -c "$BSP/common/specific/a64_media.cpp" -o "$I/a64_media.o"
$EKXX $DEFS $INCS $PRE -c "$BSP/common/specific/a64_display.cpp" -o "$I/a64_display.o"
$EKXX $DEFS $INCS $PRE -c "$BSP/common/specific/d_display.cpp" -o "$I/d_display.o"	# the NeoDisplay LDD (DP2)
$EKXX $DEFS $INCS $PRE -c "$BSP/common/specific/a64_devices.cpp" -o "$I/a64_devices.o"	# HAL 0x4e19
# Symbian's pipe LDD (RPipe, P.I.P.S. pipe(): browser WB2d), entry points renamed; a64_pipe.cpp installs it
$EKXX $DEFS $INCS $PRE -I "$EKA/include/drivers" -DInitExtension=InitExtension_pipe -DKernelModuleEntry=KernelModuleEntry_pipe \
	-DCreateLogicalDevice=CreateLogicalDevice_pipe -c "$EKA/drivers/pipe/dpipe.cpp" -o "$I/dpipe.o"
$EKXX $DEFS $INCS $PRE -c "$BSP/common/specific/a64_pipe.cpp" -o "$I/a64_pipe.o"
$EKXX $DEFS $INCS $PRE -c "$BSP/common/specific/d_gpu.cpp" -o "$I/d_gpu.o"	# the NeoGpu LDD (GX1); the board's GPU: neo_gpu_hw.h
$EKXX $DEFS $INCS $PRE -Dprivate=public -Dprotected=public \
	-c "$BSP/common/specific/a64_dbgmon.cpp" -o "$I/a64_dbgmon.o"	# the debug monitor; its thread dump reads scheduler internals
# the board's own kernel extensions and drivers (its variant.conf: variant_drivers)
ekc() { src=$1; shift; $EKXX $DEFS $INCS $PRE "$@" -c "$src" -o "$I/$(basename "$src" .cpp).o"; }
variant_drivers
# the real exstart (starts the ROM secondary), statically linked: only its entry points are renamed
$EKXX $DEFS $INCS $PRE -DKernelModuleEntry=A64ExstartEntry -DInitExtension=A64ExstartInit \
	-c "$EKA/kernel/exstart.cpp" -o "$I/exstart.o"
# the AArch32 EL0 test program (the secondary without a user ROM): exec numbers from the generated exec_enum.h,
# assembled as ARMv5TE on purpose (it runs SWP: the old-app compatibility the kernel keeps), flattened, and carried
# in the ROM's .utext
sed -n 's/^[[:space:]]*\(E[A-Za-z0-9_]*\) = \([0-9]*\),*$/	.equ \1, \2/p' "$C/kinc/kernel/exec_enum.h" > "$I/exec_enum.inc"
grep -q "EExecDebugPrint" "$I/exec_enum.inc" || { echo "exec_enum.inc: no exec numbers"; exit 1; }
arm-none-eabi-as -march=armv5te -I "$I" "$KHS/kerneltest/e32test/arm64/a32test.S" -o "$I/a32test.a32"
arm-none-eabi-objcopy -O binary "$I/a32test.a32" "$I/a32test.bin"
printf '\t.section .utext, "ax"\n\t.balign 16\n\t.global A32Test, A32TestEnd\nA32Test:\n\t.incbin "%s"\nA32TestEnd:\n' \
	"$I/a32test.bin" > "$I/a32test_rom.S"
$AS $BDEF -DA64_EKERN "$K64/boot.S" -o "$I/boot.o"
$AS "$NK64/vectors.S" -o "$I/vectors.o"
$AS "$I/a32test_rom.S" -o "$I/a32test_rom.o"
# the user-side ROM section, prelinked for its place 2 MB into the ROM (ekern.lds .uimage)
if [ "${USERSIDE:-1}" != 0 ]; then
	OUT="$OUT" BASE=$(printf '0x%08X' $((ROM_LIN + 0x200000))) sh "$HERE/tools/build-userrom.sh"
	printf '\t.section .uimage, "a"\n\t.incbin "%s"\n' "$OUT/romsect.bin" > "$I/uimage.S"
	$AS "$I/uimage.S" -o "$I/uimage.o"
	# Z:'s ROFS part, after the section (ekern.lds .urofs, a64_medrofs.cpp): ROFS=1 the whole image (read from RAM;
	# ROFS_INSTALL=1 also copies it to system_a), ROFS=flash its first 4 KB (the image is read from system_a),
	# ROFS=ramdisk its first 4 KB with the image as boot.img's ramdisk (read from RAM, past the bootloader's limit
	# on the unpacked kernel: docs filesystem.md FS7)
	case ${ROFS:-0} in
	0)		;;
	1)		printf '\t.section .urofs, "a"\n\t.incbin "%s"\n' "$OUT/user/rofs.img" > "$I/urofs.S" ;;
	flash|ramdisk)	printf '\t.section .urofs, "a"\n\t.incbin "%s", 0, 4096\n' "$OUT/user/rofs.img" > "$I/urofs.S" ;;
	*)		echo "unknown ROFS=$ROFS (0, 1, flash or ramdisk)"; exit 2 ;;
	esac
	case ${ROFS_SLOT:-} in ''|a|b) ;; *) echo "unknown ROFS_SLOT=$ROFS_SLOT (a or b)"; exit 2 ;; esac
	# FS5a: the per-block hashes ride in boot.img, the root of trust (a64_medverity.cpp checks every ROFS read)
	[ "${ROFS:-0}" = 0 ] || printf '\t.section .urofshash, "a"\n\t.incbin "%s"\n' "$OUT/user/rofs.hash" >> "$I/urofs.S"
	[ "${ROFS:-0}" = 0 ] || $AS "$I/urofs.S" -o "$I/urofs.o"
fi
[ -n "$FONT" ] && python3 "$HERE/tools/mkfont.py" "$I/font.h" >/dev/null
# dev mode: the kernel log on screen (Pixel), by default in test images (AUTOFASTBOOT), off in an install image
CONSOLE=${CONSOLE:-$([ -n "${AUTOFASTBOOT:-}" ] && echo 1 || echo 0)}
$PLAIN -I "$I" -DA64_CONSOLE="$CONSOLE" -c "$VDIR/$BOARD_SRC" -o "$I/board.o"
$PLAIN -c "$NK64/gicv3.cpp" -o "$I/gicv3.o"
$PLAIN -c "$BSP/common/specific/console_io.cpp" -o "$I/console_io.o"
# the boot stub may reach the ROM only by address, never by a call
bad=$(${X}nm -u "$I/a64boot.o" | awk '{print $2}' | grep -vE '^(_start|_E32Startup|A64VariantEntry|A64VariantInitialise|A64ExtensionEntry|A64ExstartShim|A32Test|A32TestEnd|A64_IoRegions|A64_IoRegionCount|__(rom|code|data|svdata|uimage)_[a-z]*)$' || true)
[ -z "$bad" ] || { echo "a64boot.o calls outside the boot stub: $bad"; exit 1; }

# 3. link at the native addresses
sed -e "s/KERNEL_BASE/$BASE/g" -e "s/ROM_LIN/$ROM_LIN/g" "$K64/ekern.lds" > "$I/ekern.lds"
if ! ${X}ld -m aarch64linux32 -nostdlib --no-warn-rwx-segments --orphan-handling=warn -T "$I/ekern.lds" -o "$OUT/ekern.elf" \
		"$I"/*.o "$C"/obj/*.o "$C"/nk/*.o 2>"$OUT/link.log"; then
	echo "LINK FAILED:"; grep -o "undefined reference to .*" "$OUT/link.log" | sort -u | ${X}c++filt | head -40
	grep -v "undefined reference" "$OUT/link.log" | grep -v "orphan section" | head -10
	exit 1
fi
grep -i "warning" "$OUT/link.log" | grep -vE "orphan section .(\.rela\.|\.iplt|\.igot)" | sort -u | head -10 || true	# static link: those stay empty
${X}objcopy -O binary "$OUT/ekern.elf" "$OUT/Image"
${X}size -A "$OUT/ekern.elf" | grep -E "^\.(boot|text|rodata|data|bss) "
echo "built $OUT/Image ($(wc -c < "$OUT/Image") bytes, $BOARD at $BASE)"
RAMDISK=$([ "${ROFS:-0}" = ramdisk ] && echo "$OUT/user/rofs.img") make_bootimg "$OUT/Image" "$OUT"
