# TriLayer Clarabel vendor

Offline source-built Clarabel 0.11.1 Python extension for TriLayer. Pure source archive contains unchanged original Clarabel code and 144 selected Cargo crate sources; 189 inactive dependencies are explicitly marked, fail-closed **generated resolution-only stubs**, not upstream implementations. No Intel MKL implementation is bundled. Cargo.lock is unchanged. Both x86_64 and aarch64 Linux dependency closures are retained.

Build directly with Cargo `--locked --offline --release --features python`, retaining defaults, faer, and SDP/scipy BLAS. No network, pip, maturin, wheel, toolchain installer, or global install occurs at build time. The extension and original Python shim are installed into this package's prefix; setup hooks expose that prefix. Build-directory source copies and checksums are verified. Cargo artifact records assert no stub was compiled.

## Toolchain

Rust and Cargo 1.84 or later are required. CMake checks both executables. On Jammy, install the official packages selected by `cargo-latest`. The build uses only local tools and vendored sources.

```
colcon build --packages-select trilayer_clarabel_vendor --cmake-args \
 -DTRILAYER_CLARABEL_CARGO=/usr/bin/cargo-1.91 \
 -DTRILAYER_CLARABEL_RUSTC=/usr/bin/rustc-1.91 \
 -DTRILAYER_CLARABEL_JOBS=2 -DBUILD_TESTING=ON
colcon test --packages-select trilayer_clarabel_vendor
```

Python development headers, NumPy, SciPy, CFFI, a C/C++ linker toolchain and ROS ament are required.

## Source and license provenance

`SOURCE_MANIFEST.json` retains evidence from the earlier Rust 1.85 evaluation and identifies it as historical. The official `cargo-latest` rule on Jammy supersedes the proposed compiler mappings. The source archive, original license files and Cargo lockfile remain unchanged.

`SOURCE_MANIFEST.json` gives archive and lock hashes. `provenance/` records platform closures, the filtering method, source identity, license inventory, and preceding standalone test results. Those preceding results are not substituted for this package's own build/test results. `BUILD_PROVENANCE.json` is generated on build and installed.

Retained third-party license files are in `third_party_notices/`. Thirteen missing independent license files were recovered separately by the coordinating agent and are in `supplemental_notices/` with exact commit provenance. The npyz notice is transparently assembled from upstream README copyright declarations and standard MIT grant, not claimed to be an upstream LICENSE file. The ident_case 1.0.1 supplemental MIT-option notice pairs the original MIT grant with the copyright from its pinned source header; the original dual-license declaration and LICENSE are preserved. Supplemental notices do not modify the archived vendor. Inventory records describe the original payload and therefore still indicate the original missing-file findings.

Apache-2.0 applies to glue/root; third-party expressions differ and include alternatives and LLVM/Unicode terms. Package license tags enumerate declared terms, not a statement that all alternatives are simultaneously required. Root/third-party notices and provenance must accompany redistribution. Owner review of applicable terms, system libraries and toolchain obligations, and official binary buildfarm validation remain separate from source indexing.

## Build-tree versus installed tests

Default CTest validates the newly built `vendor_work/python` modules and checks
their origin before installation; it does not need this package preinstalled.
An explicit post-install smoke test remains available by configuring
`-DTRILAYER_VENDOR_TEST_INSTALLED=ON`, then installing before that test runs.
The default OFF setting disables only the additional installed-layout check,
not numerical solver coverage. Do not enable it in a pre-install Debian build
phase. Source provenance and solver algorithms are unchanged.
