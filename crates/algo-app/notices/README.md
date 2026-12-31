# Licence texts that libraries leave out of their packages

`examples/notices.rs` puts the licence of every library in the app next to a download of it. It takes the texts from the libraries' own packages; these are for the ones that have none in there, and for code inside a library that comes from somewhere else. They are unchanged but for line ends.

| File | For | From |
| --- | --- | --- |
| `Apache-2.0.txt` | libraries under Apache-2.0 without a copy of it | the usual text, as in `ahash` 0.8.17 |
| `Inflector.txt` | `Inflector` | its version 0.11.3 on crates.io |
| `convert_case.txt` | `convert_case` | its version 0.5.0 on crates.io |
| `dlopen2.txt` | `dlopen2`, `dlopen2_derive` | `dlopen2` 0.5.0 on crates.io |
| `lz4_flex.txt` | `lz4_flex` | its version 0.11.6 on crates.io |
| `objc2.txt` | `objc2`, `objc2-encode`, `objc2-foundation`, `block2` | `LICENSE-MIT.txt` of github.com/madsmtm/objc2 (7ae07cf) |
| `objc2-before-2022.txt` | the same, for what they keep of their first author's work | `objc2` 0.2.7 on crates.io |
| `webview2-com.txt` | `webview2-com`, `webview2-com-sys`, `webview2-com-macros` | `LICENSE` of github.com/wravery/webview2-rs (edc2caf) |
| `webview2-loader.txt` | Microsoft's `WebView2LoaderStatic.lib`, which `webview2-com-sys` links into the Windows app | `Microsoft.Web.WebView2` 1.0.3650.58 on nuget.org |
| `vscode.txt` | the parts of Visual Studio Code inside `xterm.js` 6.0.0 | `LICENSE.txt` of github.com/microsoft/vscode |

`notices.rs` stops with the name of a library that has no text anywhere. Look for one in the library's other versions and in its repository, add it here and to `SUPPLIED`. A licence it doesn't know has to be read first: does it ask for more than a notice?
