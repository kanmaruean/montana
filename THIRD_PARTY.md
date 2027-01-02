# Third-party notices

Montana is MIT licensed (see `LICENSE`). Its dependencies keep their own licences.

The desktop app's downloads hold those libraries, so each carries `THIRD-PARTY-NOTICES.txt`, with every library, font and script in it and the texts of their licences, and `RUST-LIBRARY-NOTICES.html`, the Rust project's own page for the standard library. The bundle scripts write both from what is built into the app for that system. To read them without a download:

```bash
cargo run -p algo-app --example notices -- target/notices
```

Two libraries are under the Mozilla Public License 2.0, which also asks to say where their source is: `smartstring` (part of `rhai`) and, on macOS and Linux, `option-ext` (part of `wry`). Both are used unchanged, and the notices have the addresses. Whoever changes one of them has to publish the changed files.

## truck

Exact solids use [truck](https://github.com/ricosjp/truck), Copyright RICOS Co. Ltd., licensed under the [Apache License, Version 2.0](https://www.apache.org/licenses/LICENSE-2.0). The crates are used unchanged. `crates/algo-core/src/trimmed_mesh.rs` is a changed version of `src/tessellation/triangulation.rs` in `truck-meshalgo` 0.4: it was written anew to mesh one face at a time and to tell points inside an outline from those outside in less time.

## rvt-rs

`import_revit` reads Revit files with [rvt-rs](https://github.com/DrunkOnJava/rvt-rs) (the `rvt` crate), Copyright 2026 Griffin Long, licensed under the [Apache License, Version 2.0](https://www.apache.org/licenses/LICENSE-2.0), used unchanged.

"Autodesk" and "Revit" are registered trademarks of Autodesk, Inc. Montana and rvt-rs are not affiliated with, endorsed by or sponsored by Autodesk; the names only say which files are read.
