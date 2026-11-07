# For -WithNative, configure a C/C++ toolchain and its runtime directory on PATH.
# See native/README.md for the tested MinGW and CMake commands.
param(
    [string]$ReportDirectory,
    [switch]$WithNative
)
$ErrorActionPreference = 'Stop'
$repo = Split-Path -Parent $PSScriptRoot
if (-not $ReportDirectory) {
    $ReportDirectory = Join-Path $repo ('artifacts/verify-' + (Get-Date -Format 'yyyyMMdd-HHmmss-fff'))
}
$ReportDirectory = [IO.Path]::GetFullPath($ReportDirectory)
New-Item -ItemType Directory -Force -Path $ReportDirectory | Out-Null
Push-Location $repo
try {
    dotnet build Industrial.ShapeMatching.slnx -c Release
    if ($LASTEXITCODE -ne 0) { throw 'Solution build failed.' }
    dotnet run --no-build --project tests/Industrial.ShapeMatching.Tests -c Release -- --report (Join-Path $ReportDirectory 'core.json')
    if ($LASTEXITCODE -ne 0) { throw 'Core and SDK contract checks failed.' }
    dotnet run --no-build --project tests/Industrial.ShapeMatching.Kernel.Tests -c Release -- --report (Join-Path $ReportDirectory 'kernel.json')
    if ($LASTEXITCODE -ne 0) { throw 'Kernel checks failed.' }
    dotnet run --no-build --project examples/MatchImage -c Release -- --report (Join-Path $ReportDirectory 'photograph.json') --overlay (Join-Path $ReportDirectory 'photograph.svg')
    if ($LASTEXITCODE -ne 0) { throw 'Photograph example failed.' }
    if ($WithNative) {
        cmake -S native -B native/build -DCMAKE_BUILD_TYPE=Release
        if ($LASTEXITCODE -ne 0) { throw 'Native CMake configuration failed.' }
        cmake --build native/build --config Release
        if ($LASTEXITCODE -ne 0) { throw 'Native build failed.' }
        ctest --test-dir native/build -C Release --output-on-failure
        if ($LASTEXITCODE -ne 0) { throw 'Native contract checks failed.' }
    }
    dotnet pack src/Industrial.ShapeMatching/Industrial.ShapeMatching.csproj -c Release --no-build -o (Join-Path $ReportDirectory 'packages')
    if ($LASTEXITCODE -ne 0) { throw 'Local SDK packaging failed.' }
    Write-Output "Verification reports: $ReportDirectory"
}
finally { Pop-Location }
