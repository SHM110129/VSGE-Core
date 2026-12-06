# VSGC

A minimal Windows x64 C++ application that runs a compute kernel on the GPU (or any
available OpenCL device) through the Khronos OpenCL ICD loader.

The project is deliberately small: it exists to show a **fully portable Visual Studio
solution** in which the OpenCL SDK is *not* committed to the repository but is fetched
automatically the first time you build.

---

## Repository layout

```
.
├── LICENSE
├── README.md
├── .gitignore / .gitattributes
└── scr/                            # solution directory  ($(SolutionDir))
    ├── VSE.slnx                    # open THIS in Visual Studio
    ├── VSGC.vcxproj
    ├── VSGC.vcxproj.filters
    ├── Directory.Build.props       # shared paths + pinned SDK version
    ├── Directory.Build.targets     # auto-fetch step
    ├── scripts/
    │   └── fetch-opencl.ps1
    ├── VSGE_Core/                  # source code
    │   ├── main.cpp
    │   ├── opencl_utils.h
    │   └── opencl_utils.cpp
    └── OpenCL/                     # created on first build, NOT in version control
        ├── include/CL/*.h
        ├── lib/OpenCL.lib
        └── bin/OpenCL.dll
```

---

## Requirements

|         |                                                                     |
| ------- | ------------------------------------------------------------------- |
| OS      | Windows 10 / 11, **x64 only**                                       |
| IDE     | Visual Studio 2026 with the *Desktop development with C++* workload |
| SDK     | Windows 10/11 SDK (`WindowsTargetPlatformVersion` = `10.0`)         |
| Network | Required for the first build only (see *Dependencies*)              |
| Runtime | An OpenCL implementation — normally installed with your GPU driver  |

Only `x64` configurations are provided. `Win32` is intentionally unsupported, because the
fetched SDK binaries are architecture-specific.

---

## Build

### Visual Studio

1. Open **`scr\VSE.slnx`** (not the `.vcxproj` — see *Why paths use `$(ProjectDir)`*).
2. Select `Release` / `x64`.
3. **Build → Build Solution** (`Ctrl+Shift+B`).

### Command line

```bat
msbuild scr\VSE.slnx /p:Configuration=Release /p:Platform=x64
```

The executable is written to `scr\x64\Release\VSGC.exe`.

---

## Dependencies

The OpenCL SDK (headers, import library and ICD loader) is **not** stored in this
repository. It is downloaded from the official Khronos release archive into
`scr\OpenCL\` the first time the project is built, and is ignored by Git afterwards.

The pinned version and architecture live in `scr\Directory.Build.props`:

```xml
<OpenCLSdkVersion>vYYYY.MM.DD</OpenCLSdkVersion>
<OpenCLSdkArch>Win-x64</OpenCLSdkArch>
```

To upgrade, change `OpenCLSdkVersion` there and delete `scr\OpenCL\` — it will be
re-fetched on the next build.

### Offline / manual setup

If the build machine has no internet access, place the SDK manually:

```
scr\OpenCL\
├── include\CL\*.h
├── lib\OpenCL.lib
└── bin\OpenCL.dll        (optional — see note below)
```

Download the matching `OpenCL-SDK-<version>-Win-x64.zip` from
<https://github.com/KhronosGroup/OpenCL-SDK/releases>, then copy its `include`, `lib`
and `bin` folders into `scr\OpenCL\`. The fetch step is skipped as soon as
`scr\OpenCL\lib\OpenCL.lib` exists.

`OpenCL.dll` is only needed at runtime, and only if the target machine has no OpenCL
runtime installed by its GPU driver.

---

## Running

```bat
scr\x64\Release\VSGC.exe
```

If startup fails with a missing `OpenCL.dll`, install/update your GPU driver, or copy
`scr\OpenCL\bin\OpenCL.dll` next to the executable.

---

## Notes on the design

- **Kernel source is embedded.** The OpenCL C kernel is a raw string literal
  (`R"CLC(...)CLC"`) inside the C++ sources — there is no `.cl` file and no runtime
  file lookup. Add an external `.cl` file only if the kernel grows enough to make
  in-source editing painful.
- **The SDK is fetched, not vendored.** Keeps the repository at a few kilobytes and
  avoids committing ~40 MB of binaries and their licence obligations on every clone.
- **Paths are relative to the project, not to an absolute disk location.**
  `$(ProjectDir)OpenCL\include` / `\lib` are used instead of `$(SolutionDir)...` so that
  building the `.vcxproj` on its own (CI, single-project build) also works.
- **Source lives in a subfolder.** `scr\VSGE_Core\` holds all `.h` / `.cpp` files, so the
  code can be dropped into another project unchanged.

---

## Troubleshooting

| Symptom                                                              | Cause                                                        | Fix                                                                              |
| -------------------------------------------------------------------- | ------------------------------------------------------------ | -------------------------------------------------------------------------------- |
| `C1083: cannot open include file: 'CL/cl.h'`                         | SDK not fetched, or wrong include spelling                   | Check that `scr\OpenCL\include\CL\cl.h` exists; use `<CL/cl.h>` (uppercase `CL`) |
| `C1083` only in `Release`                                            | Only one configuration was edited                            | Verify every `ItemDefinitionGroup` in the `.vcxproj`                             |
| `LNK1104: cannot open file 'OpenCL.lib'`                             | Lib path wrong, or fetch failed                              | Look for the `[OpenCL]` line in the build log                                    |
| `C1010: unexpected end of file while looking for precompiled header` | New `.cpp` lacks `#include "pch.h"`                          | Add it as the first line, or set `PrecompiledHeader = NotUsing` for that file    |
| `LNK2019: unresolved external symbol`                                | `.cpp` not added to `<ClCompile>`                            | *Add → Existing Item* in Visual Studio                                           |
| `MSB8036: The Windows SDK version ... was not found`                 | SDK version hard-coded in the project                        | Set `WindowsTargetPlatformVersion` to `10.0`                                     |
| `\OpenCL\include` resolved to a drive root                           | `$(SolutionDir)` is empty when building the `.vcxproj` alone | Open the `.slnx`, or use `$(ProjectDir)` paths                                   |
| Missing `OpenCL.dll` at runtime                                      | No OpenCL runtime on the machine                             | Install the GPU driver, or ship `OpenCL.dll`                                     |

---

## Third-party notices

This project does **not** redistribute any third-party binary. At build time it downloads
and links against the Khronos OpenCL SDK, which is licensed under the **Apache License
2.0**:

- OpenCL Headers — <https://github.com/KhronosGroup/OpenCL-Headers>
- OpenCL ICD Loader — <https://github.com/KhronosGroup/OpenCL-ICD-Loader>
- OpenCL SDK releases — <https://github.com/KhronosGroup/OpenCL-SDK/releases>

If you redistribute a build that bundles `OpenCL.dll` (or any other SDK file), you must
include a copy of the Apache License 2.0 and preserve the upstream notices. If you only
distribute the source in this repository, no such obligation arises.

OpenCL is a trademark of Apple Inc., used under licence by the Khronos Group Inc.

---

## License

[MIT](LICENSE) © 2026 Haoming Shi<UR></UR>

```

```
