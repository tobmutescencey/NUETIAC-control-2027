param(
    [ValidateSet('Build', 'Flash')]
    [string]$Action = 'Build'
)

$ErrorActionPreference = 'Stop'
$projectRoot = Split-Path -Parent $PSScriptRoot
$bundleRoot = Join-Path $env:LOCALAPPDATA 'stm32cube/bundles'
$bundleManifest = Get-Content (Join-Path $projectRoot '.settings/bundles.store.json') -Raw | ConvertFrom-Json

function Find-Tool([string]$Bundle, [string]$Executable) {
    $bundleVersion = ($bundleManifest.bundles | Where-Object name -eq $Bundle | Select-Object -First 1).version
    if ($bundleVersion) {
        $candidate = Join-Path $bundleRoot "$Bundle/$bundleVersion/bin/$Executable.exe"
        if (Test-Path -LiteralPath $candidate) { return $candidate }
    }

    $installed = Get-ChildItem (Join-Path $bundleRoot $Bundle) -Directory -ErrorAction SilentlyContinue |
        Sort-Object LastWriteTime -Descending
    foreach ($version in $installed) {
        $candidate = Join-Path $version.FullName "bin/$Executable.exe"
        if (Test-Path -LiteralPath $candidate) { return $candidate }
    }

    $command = Get-Command "$Executable.exe" -ErrorAction SilentlyContinue
    if ($command) { return $command.Source }
    throw "Cannot find $Executable. Install the STM32Cube $Bundle bundle or add it to PATH."
}

function Invoke-Checked([string]$Executable, [string[]]$Arguments) {
    & $Executable @Arguments
    if ($LASTEXITCODE -ne 0) {
        throw "$Executable failed (exit code $LASTEXITCODE)."
    }
}

$cmakeExe = Find-Tool 'cmake' 'cmake'
$ninjaExe = Find-Tool 'ninja' 'ninja'
$gccExe = Find-Tool 'gnu-tools-for-stm32' 'arm-none-eabi-gcc'
$openocdExe = Find-Tool 'openocd-gdbserver' 'openocd'
$toolDirectories = @($cmakeExe, $ninjaExe, $gccExe, $openocdExe) |
    ForEach-Object { Split-Path -Parent $_ } | Select-Object -Unique
$env:PATH = ($toolDirectories -join ';') + ';' + $env:PATH

Push-Location $projectRoot
try {
    if ($Action -eq 'Build') {
        Invoke-Checked $cmakeExe @('--preset', 'Debug', "-DOPENOCD_EXE:FILEPATH=$($openocdExe.Replace('\', '/'))")
        Invoke-Checked $cmakeExe @('--build', 'build/Debug', '--parallel')
    } else {
        Invoke-Checked $cmakeExe @('--build', 'build/Debug', '--target', 'flash')
    }
} finally {
    Pop-Location
}
