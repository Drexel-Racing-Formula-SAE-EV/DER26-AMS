# Bundled FreeRTOS provenance

The current AMS tree contains inconsistent upstream version labels:

- `Source/include/task.h` reports `tskKERNEL_VERSION_NUMBER` = `V10.2.0`.
- The bundled FreeRTOS source/header banners report `FreeRTOS Kernel V10.2.1`.

The firmware does **not** rewrite those vendor files to make the labels agree.
Doing that would manufacture provenance rather than establish it.

For this r3 baseline, the exact bundled `board/Middlewares/Third_Party/FreeRTOS/Source`
tree is pinned by the repository gate to:

`SHA-256 556a53865ac8766d4830f40d7a1fa1f056115b7208b45576ee54974a44110007`

The pin was calculated from the 30 source files in the supplied `AMS60-r3.zip`
(`SHA-256 5b88b6d16b489d235586973047de68563079cc3b4eacea699413ebd60b6c0b91`).
The working tree matched the archive file for file and byte for byte. The task
header and banner version checks still apply. No vendor source was changed.

The older freeze manifest retains its original pin,
`4393c390c3939c1ce11c713c9b862ec1b27cd9a3448e73a7a48c9c11dbdc3824`.
That freeze record describes a different tree and does not prove that the r3
bundle is identical to it.

The hash is computed over every file in that directory in sorted relative-path
order, including each relative path and file bytes. Run:

```sh
python3 AMS/host_tests/tools/check_freertos_provenance.py
```

Any vendor-source change intentionally invalidates the gate and requires a
reviewed provenance update. Target build evidence must additionally record the
compiler/toolchain version, build type, source revision and deterministic build
epoch; the headless build script writes those fields into its build directory.
