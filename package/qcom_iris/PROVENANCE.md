# qcom_iris: where it is from, and what was changed

GPL-2.0-only (`LICENSE`), all of this directory. `WujiVideoDecode.c` one level up uses it and has the same licence. Compiled only with
`WUJI_VIDEO=1` (`scripts/build-wuji-legacy-display-27.py`); a kernel that links it is for the device of whoever built it: GPL-2.0-only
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

Not taken: `kernel/` (IrisMedia, VtHost, VtParavirt), `src/{IrisCore,IrisIova,IrisMmu,IrisSystem,IrisVpu}.c` and their headers, `QcomIrisColor.h`:
`WujiVideo.c` does the core, its SMMU and its memory.
