param(
    [string]$KspManagedDir = 'C:\Program Files (x86)\Steam\steamapps\common\Kerbal Space Program\KSP_x64_Data\Managed',
    [string]$Configuration = 'Release',
    [switch]$SkipTests,
    [switch]$PackageZip
)

$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $MyInvocation.MyCommand.Path

$msbuild = 'C:\Program Files\Microsoft Visual Studio\2022\Community\MSBuild\Current\Bin\MSBuild.exe'
if (-not (Test-Path $msbuild)) {
    throw "MSBuild not found at $msbuild"
}

Write-Host "Building Compi's Flyby Planner ($Configuration)..." -ForegroundColor Cyan
& $msbuild (Join-Path $root 'FlybyPlanner.sln') "/p:Configuration=$Configuration" "/p:KspManagedDir=$KspManagedDir" /nologo /v:minimal
if ($LASTEXITCODE -ne 0) { throw "Build failed with exit code $LASTEXITCODE" }

if (-not $SkipTests) {
    Write-Host "`nRunning RSS Astrodynamics Test Suite..." -ForegroundColor Cyan
    & (Join-Path $root "src\FlybyPlanner.Tests\bin\$Configuration\FlybyPlanner.Tests.exe")
    if ($LASTEXITCODE -ne 0) { throw "Tests failed with exit code $LASTEXITCODE" }
}

$modRoot = Join-Path $root 'GameData\CompisFlybyPlanner'
$pluginDir = Join-Path $modRoot 'Plugins'
New-Item -ItemType Directory -Force -Path $pluginDir | Out-Null
Copy-Item -Force (Join-Path $root "src\FlybyPlanner.Core\bin\$Configuration\FlybyPlanner.Core.dll") $pluginDir
Copy-Item -Force (Join-Path $root "src\FlybyPlanner.KSP\bin\$Configuration\CompisFlybyPlanner.dll") $pluginDir
Copy-Item -Force (Join-Path $root 'LICENSE') $modRoot

Write-Host "`nPackaged Compi's Flyby Planner v1.0 to: $modRoot" -ForegroundColor Green
Write-Host "Copy 'GameData\CompisFlybyPlanner' into your KSP GameData directory (and remove any old 'GameData\FlybyPlanner' folder)." -ForegroundColor Green

if ($PackageZip) {
    $releaseDir = Join-Path $root 'release'
    New-Item -ItemType Directory -Force -Path $releaseDir | Out-Null
    $zipPath = Join-Path $releaseDir 'CompisFlybyPlanner-v1.0.0.zip'
    if (Test-Path $zipPath) { Remove-Item -Force $zipPath }
    Compress-Archive -Path (Join-Path $root 'GameData') -DestinationPath $zipPath
    Write-Host "Created CKAN/GitHub release archive: $zipPath" -ForegroundColor Cyan
}
