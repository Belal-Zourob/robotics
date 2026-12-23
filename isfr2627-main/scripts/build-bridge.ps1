param(
    [string]$WebotsHome = 'C:\Program Files\Webots'
)

# Windows companion to build-bridge.sh; leaves the provided controller untouched.
# Packages and checksums: https://packages.msys2.org/packages/mingw-w64-x86_64-zeromq
# and https://packages.msys2.org/packages/mingw-w64-x86_64-libsodium
$ErrorActionPreference = 'Stop'
$repoRoot = Split-Path -Parent $PSScriptRoot
$bridgeDir = Join-Path $repoRoot 'webots/controllers/isfr_bridge'
$buildDir = Join-Path $bridgeDir 'build/windows'
$compilerBin = Join-Path $WebotsHome 'msys64/mingw64/bin'
$compiler = Join-Path $compilerBin 'g++.exe'
if (-not (Test-Path -LiteralPath $compiler)) {
    throw "Webots compiler not found: $compiler. Pass -WebotsHome with your installation path."
}
New-Item -ItemType Directory -Force -Path $buildDir | Out-Null

$packages = @(
    @{
        File = 'mingw-w64-x86_64-zeromq-4.3.5-5-any.pkg.tar.zst'
        SHA256 = 'cc6774083f8f94d460267ac64165306a6989ea1d35d823c3dbf0c372b2b436ca'
    },
    @{
        File = 'mingw-w64-x86_64-libsodium-1.0.22-3-any.pkg.tar.zst'
        SHA256 = 'e8d8bc169fa122eccfc3e4252615937a62fa0bd6ca21ed4912bac48d6ed2f870'
    },
    @{
        File = 'mingw-w64-x86_64-libstdc++-16.2.0-7-any.pkg.tar.zst'
        SHA256 = '578db695632bdb5bafd716958c4caa62560f3de2633680b258ae6f684201276d'
    },
    @{
        File = 'mingw-w64-x86_64-libgcc-16.2.0-7-any.pkg.tar.zst'
        SHA256 = '6d1311b397ba33be542fd46bae3de60338bfd967e95e221847f01269e98983b8'
    },
    @{
        File = 'mingw-w64-x86_64-libwinpthread-14.0.0.r598.ge3d18511f-1-any.pkg.tar.zst'
        SHA256 = '942a62a3ecafbb4f5a80016685a0e3002a8de903012eed49c213e4f5b693668a'
    }
)
foreach ($package in $packages) {
    $archive = Join-Path $buildDir $package.File
    if (-not (Test-Path -LiteralPath $archive)) {
        Write-Host "Downloading $($package.File)"
        Invoke-WebRequest -Uri "https://mirror.msys2.org/mingw/mingw64/$($package.File)" -OutFile $archive
    }
    if ((Get-FileHash -LiteralPath $archive -Algorithm SHA256).Hash -ne $package.SHA256) {
        throw "Checksum mismatch: $archive"
    }
    & tar -xf $archive -C $buildDir
    if ($LASTEXITCODE -ne 0) { throw "Extracting $archive failed" }
}

$previousPath = $env:PATH
try {
    $env:PATH = "$compilerBin;$previousPath"
    $arguments = @(
        '-std=c++17', '-O2',
        "-I$(Join-Path $WebotsHome 'include/controller/cpp')",
        "-I$(Join-Path $WebotsHome 'include/controller/c')",
        "-I$(Join-Path $bridgeDir 'vendor')",
        (Join-Path $bridgeDir 'isfr_bridge.cpp'),
        "-L$(Join-Path $WebotsHome 'lib/controller')",
        "-L$(Join-Path $buildDir 'mingw64/lib')",
        '-lCppController', '-lController', '-lzmq',
        '-o', (Join-Path $bridgeDir 'isfr_bridge.exe')
    )
    & $compiler @arguments
    if ($LASTEXITCODE -ne 0) { throw 'Bridge compilation failed' }
    foreach ($dll in @('libzmq.dll', 'libsodium-26.dll', 'libstdc++-6.dll', 'libgcc_s_seh-1.dll', 'libwinpthread-1.dll')) {
        Copy-Item -LiteralPath (Join-Path $buildDir "mingw64/bin/$dll") -Destination $bridgeDir
    }
    Write-Host "Built $(Join-Path $bridgeDir 'isfr_bridge.exe')"
    Write-Host 'Reload the world in Webots and press Play before running the Python exercise.'
} finally {
    $env:PATH = $previousPath
}
