param(
  [ValidateSet('Build','Upload','Setup','Test','UploadVerified')][string]$Action='Build',
  [ValidateSet('atmega328','atmega328old')][string]$Cpu='atmega328',
  [string]$Port,
  [ValidateSet('Practice','Large')][string]$Goal='Practice'
)
$ErrorActionPreference='Stop'
if ($Action -eq 'Test') {
  $compiler=(Get-Command g++.exe -ErrorAction SilentlyContinue).Source
  if (!$compiler) {$compiler='C:\msys64\ucrt64\bin\g++.exe'}
  if (!(Test-Path -LiteralPath $compiler)) {throw 'The desktop tests require MinGW g++.'}
  $env:Path=(Split-Path $compiler)+';'+$env:Path
  $build=Join-Path $PSScriptRoot 'build'
  New-Item -ItemType Directory -Force $build | Out-Null
  foreach ($suite in 'robot','course') {
    $binary=Join-Path $build "${suite}_test.exe"
    & $compiler -std=c++11 -O2 -Wall -Wextra -Werror "-I$PSScriptRoot/test/mock" "$PSScriptRoot/test/${suite}_test.cpp" "$PSScriptRoot/Meshmerize/CourseMap.cpp" -o $binary
    if ($LASTEXITCODE) {exit $LASTEXITCODE}
    & $binary
    if ($LASTEXITCODE) {exit $LASTEXITCODE}
  }
  exit 0
}
$toolsDir=Join-Path $env:USERPROFILE 'AppData\Local\MeshmerizeTools'
$cli=Join-Path $toolsDir 'cli\arduino-cli.exe'
$sketchbook=Join-Path $toolsDir 'sketchbook'
if (!(Test-Path -LiteralPath $cli)) {
  $tempTools=Join-Path $env:USERPROFILE 'AppData\Local\Temp\MeshmerizeTools'
  foreach ($candidate in @($toolsDir,$tempTools)) {
    $bundledCli=Join-Path $candidate 'ide-2.3.11\resources\app\lib\backend\resources\arduino-cli.exe'
    if (Test-Path -LiteralPath $bundledCli) {
      $toolsDir=$candidate
      $cli=$bundledCli
      $sketchbook=$PSScriptRoot
      break
    }
  }
}
$env:ARDUINO_DIRECTORIES_DATA=Join-Path $toolsDir 'Arduino15'
$env:ARDUINO_DIRECTORIES_DOWNLOADS=Join-Path $toolsDir 'downloads'
$env:ARDUINO_DIRECTORIES_USER=$sketchbook
$env:ARDUINO_BUILD_CACHE_PATH=Join-Path $toolsDir 'cache'
if ($Action -eq 'UploadVerified') {
  if ($Port -notmatch '^COM[0-9]+$') {throw 'Specify the Nano port using -Port COM followed by the port number.'}
  if (!(Test-Path -LiteralPath $cli)) {throw 'Arduino CLI was not found. Run Setup first.'}
  $folder=if ($Goal -eq 'Large') {'verified-large'} else {'verified-nano'}
  $hex=Join-Path $PSScriptRoot "build\$folder\Meshmerize.ino.hex"
  $expected=Get-Content -LiteralPath "$hex.sha256" -ErrorAction Stop
  if ((Get-FileHash -LiteralPath $hex -Algorithm SHA256).Hash -ne $expected) {
    throw 'Verified firmware checksum mismatch. Upload cancelled.'
  }
  Write-Output "Uploading verified $Goal firmware on $Port"
  & $cli upload --fqbn "arduino:avr:nano:cpu=$Cpu" --port $Port --input-file $hex
  exit $LASTEXITCODE
}
function Install-BoardTools {
  if (!(Test-Path $cli)) {
    New-Item -ItemType Directory -Force (Split-Path $cli) | Out-Null
    $archive=Join-Path $toolsDir 'arduino-cli.zip'
    Invoke-WebRequest -UseBasicParsing -Uri 'https://downloads.arduino.cc/arduino-cli/arduino-cli_latest_Windows_64bit.zip' -OutFile $archive
    Expand-Archive -Force $archive (Split-Path $cli)
  }
  & $cli core update-index
  if ($LASTEXITCODE) {exit $LASTEXITCODE}
  & $cli core install arduino:avr@1.8.6
  if ($LASTEXITCODE) {exit $LASTEXITCODE}
}
$coreManifest=Join-Path $env:ARDUINO_DIRECTORIES_DATA 'packages\arduino\hardware\avr\1.8.6\platform.txt'
if ($Action -eq 'Setup' -or !(Test-Path $cli) -or !(Test-Path $coreManifest)) {
  Install-BoardTools
}
if ($Action -eq 'Setup') {exit 0}
$fqbn="arduino:avr:nano:cpu=$Cpu"
$sketch=Join-Path $PSScriptRoot 'Meshmerize'
$build=Join-Path $PSScriptRoot "build\$Cpu"
& $cli compile --fqbn $fqbn --build-path $build $sketch
if ($LASTEXITCODE -or $Action -eq 'Build') {exit $LASTEXITCODE}
if ($Port -notmatch '^COM[0-9]+$') {throw 'Enter the COM port shown for your connected Nano.'}
& $cli upload --port $Port --fqbn $fqbn --input-dir $build $sketch
exit $LASTEXITCODE
