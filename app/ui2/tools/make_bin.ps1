# Copy the built rig software (engine), the new app (D3D11 + the GL measurement build), the old full app, the plugins and the config
# into app/ui2/bin (the folder TRY_IT.cmd / try_it.py use), with SHA256SUMS.txt. Refuses while any process runs from bin.
# Usage: make_bin.ps1 [-Build <dir>]   (default build dir: <repo>/app/build)
param([string]$Build = "")
if (-not $Build) { $Build = Join-Path (Resolve-Path (Join-Path $PSScriptRoot "..\..")).Path "build" }
$rel = Join-Path $Build "Release"; $bin = Join-Path (Resolve-Path (Join-Path $PSScriptRoot "..")).Path "bin"
$busy = Get-Process -ErrorAction SilentlyContinue | Where-Object { $_.Path -and $_.Path.StartsWith($bin, [StringComparison]::OrdinalIgnoreCase) }
if ($busy) { "bin in use by: " + (($busy | ForEach-Object { "$($_.Name) $($_.Id)" }) -join ", "); exit 5 }
New-Item -ItemType Directory -Force $bin | Out-Null
foreach ($f in "stewart-app.exe", "stewart-app-gl.exe", "stewart-engine.exe", "stewart-platform.exe") { Copy-Item "$rel\$f" "$bin\$f" -Force }
foreach ($d in "plugins", "config") { if (Test-Path "$bin\$d") { Remove-Item "$bin\$d" -Recurse -Force }; Copy-Item "$rel\$d" "$bin\$d" -Recurse -Force }
New-Item -ItemType Directory -Force "$bin\testtools" | Out-Null
foreach ($f in "ui2_cue_check.exe") { if (Test-Path "$rel\testtools\$f") { Copy-Item "$rel\testtools\$f" "$bin\testtools\$f" -Force } }
$lines = Get-ChildItem $bin -Recurse -File | Where-Object { $_.Name -ne "SHA256SUMS.txt" } | ForEach-Object {
  $h = (Get-FileHash $_.FullName -Algorithm SHA256).Hash.ToLower(); "$h  $($_.FullName.Substring($bin.Length + 1))" }
$lines | Set-Content "$bin\SHA256SUMS.txt" -Encoding ascii
$lines
