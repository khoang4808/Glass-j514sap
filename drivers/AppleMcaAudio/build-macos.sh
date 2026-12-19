#!/bin/zsh
# SPDX-License-Identifier: MIT
set -euo pipefail

driver=${0:A:h}
project_dir=${driver:h:h}
asahi_root=${AURORA_ASAHI_WORKSPACE:?set AURORA_ASAHI_WORKSPACE to the toolchain workspace}
wdk=${WDK_ROOT:-$asahi_root/build/deps/wdk-arm64-26100.6584/package/c}
sdk=${SDK_ROOT:-$asahi_root/build/deps/windows-sdk-cpp-26100.6584/package/c}
compiler=${CLANG_CL:-/opt/homebrew/opt/llvm/bin/clang-cl}
linker=${LINKER:-/opt/homebrew/bin/lld-link}
readobj=${LLVM_READOBJ:-/opt/homebrew/opt/llvm/bin/llvm-readobj}
out=${OUT_DIR:-$project_dir/build/apple-mca-audio}
shim=$out/wdk-clang-include
wdk_include=$wdk/Include/10.0.26100.0
sdk_include=$sdk/Include/10.0.26100.0
wdf_include=$wdk/Include/wdf/kmdf/1.33
acx_include=$wdk_include/km/acx/km/1.1
wdf_lib=$wdk/Lib/wdf/kmdf/ARM64/1.33
wdk_lib=$wdk/Lib/10.0.26100.0/km/ARM64
acx_lib=$wdk_lib/acx/km/1.1

for required in "$compiler" "$linker" "$readobj" \
    "$wdf_lib/wdfdriverentry.lib" "$acx_lib/acxstub.lib" "$acx_include/acx.h"; do
    [[ -e $required ]] || { print -u2 "missing dependency: $required"; exit 2; }
done

mkdir -p "$out" "$shim"
cp "$wdk_include/km/wdm.h" "$shim/wdm.h"
sed -i '' 's/\&##_variable/\&_variable/' "$shim/wdm.h"

typeset -a includes flags sources objects
includes=(
    /I "$shim" /I "$wdf_include" /I "$acx_include"
    /I "$wdk_include/km/crt" /I "$wdk_include/km" /I "$wdk_include/shared"
    /I "$sdk_include/shared" /I "$sdk_include/ucrt" /I "$driver" /I "$driver/../../common/adt"
)
flags=(
    --target=aarch64-pc-windows-msvc /nologo /c /O2 /W4 /WX /kernel /GS-
    /guard:cf /Zl /clang:-Wno-unknown-pragmas
    /clang:-Wno-ignored-attributes /clang:-Wno-nonportable-include-path
    /clang:-Wno-ignored-pragma-intrinsic /clang:-Wno-pragma-pack
    /clang:-Wno-microsoft-enum-forward-reference /clang:-Wno-visibility
    /clang:-Wno-deprecated-declarations /clang:-Wno-microsoft-anon-tag
    /clang:-Wno-unused-but-set-variable /clang:-Wno-switch
    /clang:-Wno-extra-tokens /clang:-Wno-static-in-inline
    /clang:-Wno-unused-function
    /D_ARM64_ /DARM64 /D_WIN64 /D_KERNEL_MODE
    /DKMDF_VERSION_MAJOR=1 /DKMDF_VERSION_MINOR=33
    /DACX_VERSION_MAJOR=1 /DACX_VERSION_MINOR=1
    /DNTDDI_VERSION=0x0A000010 /D_WIN32_WINNT=0x0A00
    ${=EXTRA_CFLAGS:-}
)
# The eight *Core.c units are the host-tested seams.  AppleI2cCore.c is reused
# from ../AppleI2c and AppleDart{,Runtime}Core.c from ../AppleDart, following
# the AppleSmc precedent of compiling a sibling driver's core directly rather
# than taking a runtime dependency on it.  AppleDartRuntimeCore is the T8110
# two-level mapping window this driver programs for the ADMAC's SID-2 stream;
# reimplementing it here would be a second copy of safety-relevant page-table
# arithmetic.
sources=(
    "$driver/AppleMcaCore.c"
    "$driver/AppleAdmacCore.c"
    "$driver/AppleNcoCore.c"
    "$driver/AppleTas2764Core.c"
    "$driver/AppleTas5770Core.c"
    "$driver/AppleSpeakerSafetyCore.c"
    "$driver/AppleAtspCore.c"
    "$driver/AppleCs42l84Core.c"
    "$driver/AppleMcaDmaCore.c"
    "$driver/AppleMcaCaptureCore.c"
    "$driver/AppleMcaRenderCore.c"
    "$driver/AppleMcaCrossoverCore.c"
    "$driver/AppleMcaSgv2Core.c"
    "$driver/AppleMcaHw.c"
    "$driver/AppleMcaSpeakerSafety.c"
    "$driver/AppleMcaAmp.c"
    "$driver/AppleMcaMca.c"
    "$driver/AppleMcaDma.c"
    "$driver/AppleMcaSense.c"
    "$driver/AppleMcaRender.c"
    "$driver/AppleMcaJack.c"
    "$driver/AppleMcaAcx.c"
    "$driver/AppleMcaAcxRender.c"
    "$driver/AppleMcaAudio.c"
    "$driver/../AppleI2c/AppleI2cCore.c"
    "$driver/../AppleDart/AppleDartCore.c"
    "$driver/../AppleDart/AppleDartRuntimeCore.c"
    # The tree's one ACPI _DSD package walker.  Compiled in rather than
    # duplicated, following the AppleI2cCore/AppleDartCore precedent above;
    # nothing in it is GPU-specific but that is where it was first written.
    "$driver/../AppleAgxGpu/cores/agx-dsd-core/agx_dsd.c"
)
objects=()
for source in $sources; do
    object=$out/${source:t:r}.obj
    "$compiler" $flags $includes "/Fo$object" -- "$source"
    objects+=("$object")
done

"$linker" /driver /machine:arm64 /subsystem:native,10.0 /osversion:10.0 \
    /stack:0x40000 /guard:cf /nodefaultlib /tsaware:no \
    /merge:memcmp_=.text /merge:memcpy_=.text /merge:memmove_=.text \
    /merge:memset_=.text /section:.text,ERP /section:.rdata,RP \
    /section:.data,RWP /section:.pdata,RP /entry:FxDriverEntry \
    /debug:full /timestamp:0 "/out:$out/AppleMcaAudio.sys" \
    "/pdb:$out/AppleMcaAudio.pdb" $objects \
    "$acx_lib/acxstub.lib" \
    "$wdf_lib/wdfdriverentry.lib" "$wdf_lib/wdfldr.lib" \
    "$wdk_lib/ntoskrnl.lib" "$wdk_lib/hal.lib" "$wdk_lib/libcntpr.lib" \
    "$wdk_lib/ksguid.lib" "$wdk_lib/bufferoverflowfastfailk.lib"

sed 's/\$ARCH\$/arm64/g' "$driver/AppleMcaAudio.inx" > "$out/AppleMcaAudio.inf"
headers=$("$readobj" --file-headers --coff-imports "$out/AppleMcaAudio.sys")
[[ $headers == *IMAGE_FILE_MACHINE_ARM64* &&
   $headers == *"Name: WDFLDR.SYS"* ]] || {
    print -u2 "AppleMcaAudio architecture or KMDF import is invalid"
    exit 3
}
shasum -a 256 "$out/AppleMcaAudio.sys" "$out/AppleMcaAudio.pdb" \
    "$out/AppleMcaAudio.inf" > "$out/SHA256SUMS.txt"
print "AppleMcaAudio ARM64 package built at $out"
cat "$out/SHA256SUMS.txt"
