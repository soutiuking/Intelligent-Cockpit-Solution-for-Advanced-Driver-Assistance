$ErrorActionPreference = 'Stop'
$projectRoot = Split-Path -Parent $PSScriptRoot
$workspaceRoot = Split-Path -Parent $projectRoot
$sdkRoot = Join-Path $workspaceRoot '.tooling\android-sdk'
$artifacts = Join-Path $projectRoot 'artifacts'
$localGradle = Join-Path $workspaceRoot '.tooling\gradle\gradle-8.10.2\bin\gradle.bat'
$wrapper = Join-Path $projectRoot 'gradlew.bat'

$javaCandidates = @(
    $env:JAVA_HOME
    'C:\Program Files\Microsoft\jdk-17.0.12.7-hotspot'
) | Where-Object { $_ -and (Test-Path (Join-Path $_ 'bin\jpackage.exe')) }
$javaHome = $javaCandidates | Select-Object -First 1
if (-not $javaHome) {
    throw 'JDK 17 with jpackage was not found. Set JAVA_HOME and retry.'
}

$env:JAVA_HOME = $javaHome
$env:ANDROID_HOME = $sdkRoot
$env:ANDROID_SDK_ROOT = $sdkRoot
$env:GRADLE_USER_HOME = Join-Path $workspaceRoot '.tooling\gradle-home'

if (-not (Test-Path (Join-Path $sdkRoot 'platforms\android-35'))) {
    throw 'Android SDK Platform 35 is not installed.'
}
if (Test-Path $localGradle) {
    $gradle = $localGradle
} elseif (Test-Path $wrapper) {
    $gradle = $wrapper
} else {
    throw 'Gradle 8.10.2 and gradlew.bat were not found.'
}

"sdk.dir=$($sdkRoot.Replace('\', '/'))" |
    Set-Content -Encoding ASCII (Join-Path $projectRoot 'local.properties')

Push-Location $projectRoot
try {
    & $gradle :composeApp:assembleDebug :composeApp:createDistributable --no-daemon '-Pkotlin.compiler.execution.strategy=in-process'
    if ($LASTEXITCODE -ne 0) { throw "Gradle build failed: $LASTEXITCODE" }

    New-Item -ItemType Directory -Force -Path $artifacts | Out-Null
    $apk = Join-Path $projectRoot 'composeApp\build\outputs\apk\debug\composeApp-debug.apk'
    $desktop = Join-Path $projectRoot 'composeApp\build\compose\binaries\main\app\SmartDriveClient'
    $apkTarget = Join-Path $artifacts 'SmartDriveClient-android-debug.apk'
    $zipTarget = Join-Path $artifacts 'SmartDriveClient-windows-portable.zip'
    $desktopVersion = (Get-Item (Join-Path $desktop 'SmartDriveClient.exe')).VersionInfo.ProductVersion
    $desktopTarget = Join-Path $artifacts "SmartDriveClient-windows-portable-$desktopVersion"
    Copy-Item -LiteralPath $apk -Destination $apkTarget -Force
    New-Item -ItemType Directory -Force -Path $desktopTarget | Out-Null
    Copy-Item -LiteralPath $desktop -Destination $desktopTarget -Recurse -Force
    Compress-Archive -LiteralPath $desktop -DestinationPath $zipTarget -CompressionLevel Optimal -Force

    Get-FileHash -Algorithm SHA256 $apkTarget,$zipTarget |
        ForEach-Object { "$($_.Hash)  $([IO.Path]::GetFileName($_.Path))" } |
        Set-Content -Encoding ASCII (Join-Path $artifacts 'SHA256SUMS.txt')

    Write-Output "Android APK: $apkTarget"
    Write-Output "Windows folder: $desktopTarget"
    Write-Output "Windows ZIP: $zipTarget"
    Get-Content (Join-Path $artifacts 'SHA256SUMS.txt')
} finally {
    Pop-Location
}
