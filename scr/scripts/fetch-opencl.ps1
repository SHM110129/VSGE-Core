param(
    [string]$Version = "v2025.07.23",
    [string]$Arch    = "Win-x64",
    [string]$Dest    = ""
)
$ErrorActionPreference = "Stop"
$projRoot = Split-Path -Parent $PSScriptRoot
if (-not $Dest) { $Dest = Join-Path $projRoot "OpenCL" }
$marker = Join-Path $Dest "lib\OpenCL.lib"
$stamp  = Join-Path $Dest ".sdk-info"
if ((Test-Path $marker) -and (Test-Path $stamp) -and
    ((Get-Content $stamp -Raw) -match [regex]::Escape("$Version|$Arch"))) {
    Write-Host "[OpenCL] Already ready below ($Version / $Arch), skipping" -ForegroundColor Green
    return
}
$zipName = "OpenCL-SDK-$Version-$Arch.zip"
$url     = "https://github.com/KhronosGroup/OpenCL-SDK/releases/download/$Version/$zipName"
$zip     = Join-Path $env:TEMP $zipName
Write-Host "[OpenCL] Download $url" -ForegroundColor Cyan
[Net.ServicePointManager]::SecurityProtocol = [Net.SecurityProtocolType]::Tls12
Invoke-WebRequest -Uri $url -OutFile $zip -UseBasicParsing
$tmp = Join-Path $env:TEMP ("ocl_" + [guid]::NewGuid().ToString("N"))
Expand-Archive -Path $zip -DestinationPath $tmp -Force
$inner = Join-Path $tmp "OpenCL-SDK-$Version-$Arch"
if (-not (Test-Path $inner)) {
    $first = Get-ChildItem $tmp -Directory | Select-Object -First 1
    if (-not $first) { throw "The compressed file has a weird structure" }
    $inner = $first.FullName
}
if (Test-Path $Dest) { Remove-Item $Dest -Recurse -Force }
New-Item -ItemType Directory -Force -Path $Dest | Out-Null
foreach ($sub in @("include","lib","bin")) {
    $src = Join-Path $inner $sub
    if (Test-Path $src) { Copy-Item $src -Destination $Dest -Recurse -Force; Write-Host "[OpenCL]   + $sub" }
}
if (-not (Test-Path (Join-Path $Dest "include\CL\cl.h"))) { throw "Missing include\CL\cl.h" }
if (-not (Test-Path $marker))                             { throw "Missing lib\OpenCL.lib" }
if (-not (Test-Path (Join-Path $Dest "bin\OpenCL.dll"))) {
    Write-Host "[OpenCL] There's no binOpenCL.dll in the package, it uses the system one at runtime (you need to have the graphics driver installed)" -ForegroundColor Yellow
}
"$Version|$Arch" | Set-Content $stamp -Encoding ASCII
Remove-Item $tmp, $zip -Recurse -Force -ErrorAction SilentlyContinue
Write-Host "[OpenCL] Done → $Dest" -ForegroundColor Green