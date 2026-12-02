# Configure + build the desktop app tree (old app, rig software "engine", new app, plugins) at below-normal priority, one job (/m:1).
# Usage: build.ps1 [-Build <dir>] [-Deps <_deps dir>] [-Target t] [-Config] [-Log name]
#   -Build  the build directory (default: <repo>/app/build)
#   -Deps   an existing FetchContent _deps folder to build offline (glfw-src, imgui-src, implot-src, cjson-src); default: download
# Logs go to <build>/logs. If the environment variable STEWART_RIG_BUSY names a file that exists, nothing is built.
param([string]$Build = "", [string]$Deps = "", [string]$Target = "", [switch]$Config, [string]$Log = "build")
if ($env:STEWART_RIG_BUSY -and (Test-Path $env:STEWART_RIG_BUSY)) { "RIG_BUSY present: not building"; exit 9 }
$env:MSBUILDDISABLENODEREUSE = '1'
$src = (Resolve-Path (Join-Path $PSScriptRoot "..\..")).Path
if (-not $Build) { $Build = Join-Path $src "build" }
$out = Join-Path $Build "logs"
New-Item -ItemType Directory -Force $out | Out-Null
function Run($exe, $args2, $log) {
  $p = Start-Process -FilePath $exe -ArgumentList $args2 -NoNewWindow -PassThru -RedirectStandardOutput "$out\$log.log" -RedirectStandardError "$out\$log.err"
  $null = $p.Handle
  try { $p.PriorityClass = 'BelowNormal' } catch {}
  $p.WaitForExit(); return $p.ExitCode
}
if ($Config -or -not (Test-Path "$Build\CMakeCache.txt")) {
  $cfg = @("-S", "`"$src`"", "-B", "`"$Build`"")
  if ($Deps) {
    $d = $Deps.Replace('\', '/')
    $cfg += @("-DFETCHCONTENT_FULLY_DISCONNECTED=ON", "-DFETCHCONTENT_SOURCE_DIR_GLFW=$d/glfw-src", "-DFETCHCONTENT_SOURCE_DIR_IMGUI=$d/imgui-src",
              "-DFETCHCONTENT_SOURCE_DIR_IMPLOT=$d/implot-src", "-DFETCHCONTENT_SOURCE_DIR_CJSON=$d/cjson-src")
  }
  $e = Run "cmake" $cfg "config"
  "CONFIG_EXIT=$e"; if ($e -ne 0) { exit $e }
}
$a = @("--build", "`"$Build`"", "--config", "Release", "--", "/m:1", "/p:CL_MPCount=1")
if ($Target) { $a = @("--build", "`"$Build`"", "--config", "Release", "--target", $Target, "--", "/m:1", "/p:CL_MPCount=1") }
$e = Run "cmake" $a $Log; "BUILD_EXIT=$e"; exit $e
