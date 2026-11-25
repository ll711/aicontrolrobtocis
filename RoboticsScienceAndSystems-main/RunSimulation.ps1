param(
    [string]$ProcessingRoot = (Join-Path $PSScriptRoot '.tools/processing4/Processing'),
    [string]$SimulationScript = '',
    [string]$TracePath = '',
    [switch]$Software2D,
    [switch]$BuildOnly
)
$ErrorActionPreference = 'Stop'
$processingLocation = (Resolve-Path -LiteralPath $ProcessingRoot).Path
$processingResources = Join-Path $processingLocation 'app/resources'
$processingJava = Join-Path $processingResources 'jdk/bin/java.exe'
if (-not (Test-Path -LiteralPath $processingJava)) {
    throw 'Expected Processing 4 distribution with app/resources/jdk. Pass -ProcessingRoot PATH.'
}

# Processing keeps its settings in %APPDATA% and its sketchbook in
# <home>/Documents. Restricted shells cannot create folders there and Processing
# then refuses to start ("Settings issues" / "You forgot your sketchbook"), so
# fall back to project-local folders when the system ones are not writable.
function Test-WritableFolder([string]$Path) {
    if ([string]::IsNullOrWhiteSpace($Path)) { return $false }
    try {
        if (-not (Test-Path -LiteralPath $Path)) { return $false }
        # Processing creates sub-folders, so probe a directory, not a file.
        $probe = Join-Path $Path ("processing-probe-" + [Guid]::NewGuid().ToString('N'))
        New-Item -ItemType Directory -Path $probe -ErrorAction Stop | Out-Null
        Remove-Item -LiteralPath $probe -ErrorAction SilentlyContinue
        return $true
    }
    catch { return $false }
}

$jvmArguments = @()
$systemHome = [Environment]::GetFolderPath('UserProfile')
if (-not (Test-WritableFolder $env:APPDATA) -or -not (Test-WritableFolder $env:LOCALAPPDATA) `
    -or -not (Test-WritableFolder (Join-Path $systemHome 'Documents'))) {
    $hostRoot = Join-Path $PSScriptRoot '.tools/host'
    $userHome = (New-Item -ItemType Directory -Force -Path (Join-Path $hostRoot 'home')).FullName
    $sketchbook = (New-Item -ItemType Directory -Force -Path (Join-Path $hostRoot 'sketchbook')).FullName
    $env:APPDATA = (New-Item -ItemType Directory -Force -Path (Join-Path $hostRoot 'Roaming')).FullName
    $env:LOCALAPPDATA = (New-Item -ItemType Directory -Force -Path (Join-Path $hostRoot 'Local')).FullName
    New-Item -ItemType Directory -Force -Path (Join-Path $userHome 'Documents') | Out-Null
    $jvmArguments += "-Duser.home=$userHome"
    $env:USERPROFILE = $userHome
    if (-not (Test-WritableFolder $env:TEMP)) {
        $env:TEMP = (New-Item -ItemType Directory -Force -Path (Join-Path $hostRoot 'tmp')).FullName
        $env:TMP = $env:TEMP
    }
    # Processing only reads sketchbook.path from its preferences file.
    $preferencesDirectory = Join-Path $env:APPDATA 'Processing'
    New-Item -ItemType Directory -Force -Path $preferencesDirectory | Out-Null
    $preferencesFile = Join-Path $preferencesDirectory 'preferences.txt'
    $preferences = @()
    if (Test-Path -LiteralPath $preferencesFile) {
        $preferences = @(Get-Content -LiteralPath $preferencesFile |
            Where-Object { $_ -notmatch '^sketchbook\.path=' })
    }
    $preferences += ('sketchbook.path=' + ($sketchbook -replace '\\', '/'))
    Set-Content -LiteralPath $preferencesFile -Value $preferences -Encoding ASCII
}

$processingBuild = Join-Path $PSScriptRoot ('build-host/processing-' + [Guid]::NewGuid().ToString('N'))
$processingAction = if ($BuildOnly) { '--build' } else { '--run' }
# Optional reproducible GUI automation and run trace (see DigitalTwin/Automation.pde).
# The --run launcher starts the sketch in a child JVM, so pass both a system
# property and an environment variable; the sketch accepts either.
if ($SimulationScript) {
    $jvmArguments += "-Ddigitaltwin.script=$SimulationScript"
    $env:DIGITALTWIN_SCRIPT = $SimulationScript
}
if ($TracePath) {
    $jvmArguments += "-Ddigitaltwin.trace=$TracePath"
    $env:DIGITALTWIN_TRACE = $TracePath
}
# Processing 4.5.7 renders through a volatile-image BufferStrategy. On a HiDPI
# Windows desktop that strategy throws
#   NullPointerException ... BltBufferStrategy.revalidate ... backBuffers is null
# as soon as the window is moved, re-stacked or occluded, which freezes draw().
# Forcing the software 2D pipeline avoids the crash. It must reach the child JVM
# that Processing starts for the sketch, so it goes through _JAVA_OPTIONS.
if ($Software2D) { $env:_JAVA_OPTIONS = '-Dsun.java2d.d3d=false' }
# Processing writes progress and warnings to stderr; with ErrorActionPreference
# Stop that would abort the launcher before the sketch window opens.
$previousPreference = $ErrorActionPreference
$ErrorActionPreference = 'Continue'
& $processingJava @jvmArguments "-Dcompose.application.resources.dir=$processingResources" '-Dprocessing.version=4.5.7' `
    -cp (Join-Path $processingLocation 'app/*') processing.mode.java.Commander `
    "--sketch=$(Join-Path $PSScriptRoot 'DigitalTwin')" "--output=$processingBuild" $processingAction
$processingExit = $LASTEXITCODE
$ErrorActionPreference = $previousPreference
if ($processingExit -ne 0) { throw "Processing failed with exit code $processingExit" }
Write-Output "Processing build: $processingBuild"
