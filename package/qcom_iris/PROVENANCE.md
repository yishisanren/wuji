# qcom_iris: where it is from, and what was changed

GPL-2.0-only (`LICENSE`), all of this directory. `WujiVideoDecode.c` and `WujiVideoMedia.c` one level up use it and have the
same licence. On macOS they are the component `wuji.component.video`, beside the kernel; on iPadOS they are compiled only with
`WUJI_VIDEO=1` (`scripts/build-wuji-legacy-display-27.py`), and a kernel that links it is for the device of whoever built it: GPL-2.0-only
does not go together with XNU's APSL-2.0 and Apple's kexts in a binary that is passed on.

Source: `board/opd2515/package/qcom_iris/` of the OPPO Pad Mini port's release v0.5.1, `opd2515-v0.5.1-src.tar.gz`, SHA-256
`51d951e40e287e3d2206a11cf17ee569b10d35c253b6ea6ea79683c7504b9803`. By its notices that is UniXNU/QcomIris (Copyright (c) 2026, UniXNU
contributors) on Linux's `drivers/media/platform/qcom/iris` (Copyright (c) 2022-2024 Qualcomm Innovation Center, Inc.).

| File | Change | Why |
|---|---|---|
| `deps/linux/…/iris/iris_vpu_buffer.c` | Linux patch "media: iris: add iris4 specific H265 line buffer calculation" (0265) | Iris 4's own formula of the HEVC line buffer |
| the same | Linux patch "media: iris: vpu4x: size the decoder OPB line buffer for 10-bit" (0289) | two bytes a sample; the vendor firmware refuses START with less |
| `shim/iris_instance.h` | `iris_fmt_is_10bit()` added | 0289 asks for it; it is in Linux's `iris_utils.c` |

Both patches are from `patches/` of https://github.com/Reixo0/nx809j-mainline at `3b168ff941b8c97f29d352eca33c30d9591cd1f3`, applied as they
are. Every other file is byte for byte the source's: `LICENSE`, `src/{IrisSession,IrisBuffers,IrisHfi}.c`,
`include/{QcomIrisSession,QcomIrisHfi,QcomIrisBuffers}.h`, `shim/linux/types.h`, `deps/linux/…/iris/{iris_hfi_gen1_defines,iris_hfi_gen2_defines,iris_vpu_buffer}.h`.

Not taken: `kernel/IrisMedia.cpp`, `src/{IrisCore,IrisIova,IrisMmu,IrisSystem,IrisVpu}.c` and their headers, `QcomIrisColor.h`:
`WujiVideo.c` does the core, its SMMU and its memory, and there is one owner of them, not two.

## One level up: VideoToolbox's channel

These are from the same release's `kernel/`, which its own headers put under BSD-2-Clause-Patent, or new. They are not here because they
are not GPL; they are part of every macOS kernel, and of one for iPadOS with `WUJI_VIDEO=1`.

| File | Licence | From | What is different, and why |
|---|---|---|---|
| `WujiVtWire.h` | BSD-2-Clause-Patent | `kernel/VtWire.h` | cut down to what a decoder needs; every length is checked before it is used, also in the property lists |
| `WujiVtParavirt.cpp` | BSD-2-Clause-Patent | `kernel/VtParavirt.cpp`, the surface part of `kernel/VtHost.cpp` | a message is copied before it is read; a call and a close may run side by side; the queue never waits; a program's surfaces are written to only where the picture fits; no encoder |
| `WujiVtHost.cpp`, `WujiVt.h` | BSD-2-Clause-Patent | the messages and answers of `kernel/VtHost.cpp`; the code is new | theirs lends the core to several sessions by throwing sessions out and playing their streams again, and waits with its locks held; here is one session, a budget for its input, a thread of its own, and nothing taken from anybody |
| `WujiVideoMedia.c` | GPL-2.0-only | new, in the place of `kernel/IrisMedia.cpp` | calls the session code here, hence the licence |
| `WujiVideoMedia.h` | BSD-2-Clause-Patent | new | an interface, no code of theirs |
