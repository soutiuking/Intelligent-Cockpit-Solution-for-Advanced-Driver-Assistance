$ErrorActionPreference = 'Stop'
$projectRoot = Split-Path -Parent $PSScriptRoot
$workspaceRoot = Split-Path -Parent $projectRoot
$localGradle = Join-Path $workspaceRoot '.tooling\gradle\gradle-8.10.2\bin\gradle.bat'
$wrapper = Join-Path $projectRoot 'gradlew.bat'
$javaCandidates = @(
    $env:JAVA_HOME
    'C:\Program Files\Microsoft\jdk-17.0.12.7-hotspot'
) | Where-Object { $_ -and (Test-Path (Join-Path $_ 'bin\java.exe')) }
$javaHome = $javaCandidates | Select-Object -First 1
if (-not $javaHome) {
    throw 'JDK 17 was not found. Set JAVA_HOME and retry.'
}
if (Test-Path $localGradle) {
    $gradle = $localGradle
} elseif (Test-Path $wrapper) {
    $gradle = $wrapper
} else {
    throw 'Gradle 8.10.2 and gradlew.bat were not found.'
}
$env:JAVA_HOME = $javaHome
$env:GRADLE_USER_HOME = Join-Path $workspaceRoot '.tooling\gradle-home'
Push-Location $projectRoot
try {
    & $gradle :composeApp:run --no-daemon
    if ($LASTEXITCODE -ne 0) { throw "Windows client failed to start: $LASTEXITCODE" }
} finally {
    Pop-Location
}
