[CmdletBinding()]
param(
    [string]$TempRoot = [IO.Path]::GetTempPath(),
    [string[]]$Targets,
    [switch]$IncludePreview
)

$ErrorActionPreference = 'Stop'
# Robocopy uses nonzero exit codes for successful copies.
$PSNativeCommandUseErrorActionPreference = $false

if (-not $env:IDF_PATH) {
    throw 'Activate ESP-IDF in this PowerShell session before running this script.'
}

$idfPy = Join-Path $env:IDF_PATH 'tools/idf.py'
if (-not (Test-Path -LiteralPath $idfPy -PathType Leaf)) {
    throw "idf.py was not found at '$idfPy'. Check IDF_PATH and activate ESP-IDF."
}

$python = Get-Command python -CommandType Application | Select-Object -First 1 -ExpandProperty Source
$componentName = Split-Path -Leaf $PSScriptRoot
if ($componentName -match '[^\x21-\x7E]') {
    throw 'Use an ASCII component directory name without spaces.'
}

# Resolve Windows short names and junctions before checking the actual path.
$resolveTempRoot = @"
from pathlib import Path
import sys

temp_root = Path(sys.argv[1]).resolve(strict=True)
source = Path(sys.argv[2]).resolve(strict=True)
if not temp_root.is_dir() or any(not ('!' <= char <= '~') for char in str(temp_root)):
    sys.exit('The temporary root must be an existing ASCII path without spaces.')
if source == temp_root or source in temp_root.parents:
    sys.exit('The temporary root must be outside the component directory.')
print(temp_root)
"@
$resolvedTempRoot = & $python -c $resolveTempRoot $TempRoot $PSScriptRoot
if ($LASTEXITCODE -ne 0) {
    throw 'Choose a writable temporary root with -TempRoot, for example -TempRoot F:\esp_work.'
}

$runName = 'epaper-3in97-' + [Guid]::NewGuid().ToString('N').Substring(0, 12)
$workDir = (New-Item -ItemType Directory -Path (Join-Path $resolvedTempRoot $runName)).FullName
# Keep the component directory name so the example's override_path still resolves.
$componentCopy = Join-Path $workDir $componentName
Write-Host "Temporary workspace: $workDir"

$copyArgs = @(
    $PSScriptRoot, $componentCopy, '/E', '/XJ', '/R:0', '/W:0',
    '/NFL', '/NDL', '/NJH', '/NJS', '/NP',
    '/XD', '.git', 'build', 'build_*', 'build-gcc-*', 'dist', 'managed_components', 'logs',
    '/XF', 'dependencies.lock', 'sdkconfig', 'sdkconfig.old', 'sdkconfig.gcc-*'
)
& robocopy.exe @copyArgs
if ($LASTEXITCODE -ge 8) {
    throw "Copy failed (Robocopy exit code $LASTEXITCODE). Workspace: $workDir"
}

$exampleDir = Join-Path $componentCopy 'examples/basic'
$previousToolchain = $env:IDF_TOOLCHAIN
$previousTarget = $env:IDF_TARGET

Push-Location -LiteralPath $exampleDir
try {
    $env:IDF_TOOLCHAIN = 'gcc'
    Remove-Item Env:IDF_TARGET -ErrorAction SilentlyContinue

    $preview = @()
    if ($IncludePreview) {
        $preview = @('--preview')
    }
    $supported = & $python $idfPy @preview --list-targets
    if ($LASTEXITCODE -ne 0) {
        throw 'Could not list ESP-IDF targets.'
    }
    $supported = @($supported | Where-Object { $_ -match '^esp[0-9a-z]+$' })
    if (-not $supported.Count) {
        throw 'No ESP-IDF hardware targets found.'
    }
    if (-not $Targets) {
        $Targets = $supported
    }
    foreach ($target in $Targets) {
        if ($target -cnotin $supported) {
            throw "Unsupported target '$target'. For preview chips, use -IncludePreview."
        }
    }

    $logDir = (New-Item -ItemType Directory -Path (Join-Path $workDir 'logs')).FullName
    $failed = @()
    foreach ($target in $Targets) {
        $buildDir = "build/$target"
        $log = Join-Path $logDir "$target.log"
        Write-Host "Building $target (log: $log)"
        & $python $idfPy @preview --no-ccache -B $buildDir -D "IDF_TARGET=$target" -D "SDKCONFIG=$buildDir/sdkconfig" build *> $log
        if ($LASTEXITCODE -ne 0) {
            $failed += $target
            Get-Content -Tail 20 -LiteralPath $log
        } else {
            Write-Host "$target firmware directory: $(Join-Path $exampleDir $buildDir)"
        }
    }
    if ($failed.Count) {
        throw "Build failed for $($failed -join ', '). Logs: $logDir"
    }
}
finally {
    $env:IDF_TOOLCHAIN = $previousToolchain
    $env:IDF_TARGET = $previousTarget
    Pop-Location
}
