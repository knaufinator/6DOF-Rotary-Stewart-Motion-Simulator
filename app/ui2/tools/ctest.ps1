# ctest of the desktop app build at below-normal priority, one test at a time.
# Usage: ctest.ps1 [-Build <dir>] -Name tag [-Regex r] [-Exclude r] [-ExcludeLabel l]   (default build dir: <repo>/app/build; logs in <build>/logs)
# If the environment variable STEWART_RIG_BUSY names a file that exists, nothing runs.
param([string]$Build = "", [string]$Name = "ctest", [string]$Regex = "", [string]$Exclude = "", [string]$ExcludeLabel = "")
if ($env:STEWART_RIG_BUSY -and (Test-Path $env:STEWART_RIG_BUSY)) { "RIG_BUSY present: not testing"; exit 9 }
if (-not $Build) { $Build = Join-Path (Resolve-Path (Join-Path $PSScriptRoot "..\..")).Path "build" }
$out = Join-Path $Build "logs"
New-Item -ItemType Directory -Force $out | Out-Null
$a = @("--test-dir", "`"$Build`"", "-C", "Release", "--output-on-failure", "--timeout", "1800", "-j", "1")
if ($Regex) { $a += @("-R", "`"$Regex`"") }
if ($Exclude) { $a += @("-E", "`"$Exclude`"") }
if ($ExcludeLabel) { $a += @("-LE", $ExcludeLabel) }
$p = Start-Process -FilePath "ctest" -ArgumentList $a -NoNewWindow -PassThru -RedirectStandardOutput "$out\$Name.log" -RedirectStandardError "$out\$Name.err"
$null = $p.Handle
try { $p.PriorityClass = 'BelowNormal' } catch {}
$p.WaitForExit(); "CTEST_EXIT=$($p.ExitCode)"; exit $p.ExitCode
