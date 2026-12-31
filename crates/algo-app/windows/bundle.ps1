# Build a portable Montana for Windows into target\release\bundle: a .zip with Montana.exe, which
# runs from any folder.
#
# Run it on Windows: powershell -ExecutionPolicy Bypass -File crates\algo-app\windows\bundle.ps1
#
# It is not signed, so Windows warns when others start it for the first time. The PC that runs it
# needs the Microsoft Edge WebView2 Runtime, which Windows 11 has and Windows 10 mostly has.
$ErrorActionPreference = 'Stop'

function Invoke-Cargo {
    $out = & cargo @args
    if ($LASTEXITCODE -ne 0) { throw "cargo $args failed" }
    $out
}

$flags = $env:RUSTFLAGS
Push-Location (Join-Path $PSScriptRoot '..\..\..')
try {
    $target = if ($env:CARGO_TARGET_DIR) { $env:CARGO_TARGET_DIR } else { 'target' }
    # With the C runtime inside, so that the PC needs no Visual C++ Redistributable.
    $env:RUSTFLAGS = "$flags -C target-feature=+crt-static".Trim()
    Invoke-Cargo build --release -p algo-app --bin montana-app --example notices
    $version = (Invoke-Cargo pkgid -p algo-app) -replace '.*[#@]', ''
    $machine = ((& rustc -vV) -match '^host: ') -replace '^host: ([^-]+)-.*', '$1'

    $bundle = Join-Path $target 'release\bundle'
    $folder = Join-Path $bundle 'Montana'
    $zip = Join-Path $bundle "Montana-$version-windows-$machine.zip"
    foreach ($old in $folder, $zip) {
        if (Test-Path -LiteralPath $old) { Remove-Item -LiteralPath $old -Recurse -Force }
    }
    New-Item -ItemType Directory -Force $folder | Out-Null
    Copy-Item -LiteralPath (Join-Path $target 'release\montana-app.exe') (Join-Path $folder 'Montana.exe')
    Copy-Item -LiteralPath 'LICENSE' (Join-Path $folder 'LICENSE.txt')
    & (Join-Path $target 'release\examples\notices.exe') $folder
    if ($LASTEXITCODE -ne 0) { throw 'writing the licence notices failed' }
    Compress-Archive -LiteralPath $folder -DestinationPath $zip
    Write-Output "Built $zip"
}
finally {
    $env:RUSTFLAGS = $flags
    Pop-Location
}
