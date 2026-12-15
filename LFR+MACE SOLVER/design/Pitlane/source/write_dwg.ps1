param(
    [string]$Cache = (Join-Path (Split-Path -Parent $PSScriptRoot) '.cache'),
    [string]$CadAssembly = '',
    [string]$CoreConsole = 'C:\Program Files\Autodesk\AutoCAD 2027\accoreconsole.exe'
)
$ErrorActionPreference = 'Stop'
$drawingFolder = Split-Path -Parent $PSScriptRoot
if (Test-Path $CoreConsole) {
    $scriptPath = Join-Path $Cache '_save_dwg.scr'
    try {
        foreach ($name in @('Pitlane_chassis','Pitlane_assembly')) {
            $inputPath = Join-Path $Cache ($name + '.dxf')
            $nativePath = Join-Path $drawingFolder ($name + '.dwg')
            $tempPath = Join-Path $Cache ($name + '_native.dwg')
            if (Test-Path $tempPath) { Remove-Item $tempPath -Force }
            Set-Content -Path $scriptPath -Encoding ASCII -Value "_AUDIT`n_Y`n_SAVEAS`n2018`n`"$tempPath`"`n_QUIT`n"
            & $CoreConsole /i $inputPath /s $scriptPath | Out-Null
            if (!(Test-Path $tempPath)) { throw "AutoCAD Core Console failed to write $name.dwg" }
            try {
                Copy-Item $tempPath $nativePath -Force
                Remove-Item $tempPath -Force
                Write-Output "$name saved via AutoCAD Core Console."
            } catch {
                Write-Warning "$name.dwg is locked by another process (close it in AutoCAD and re-run write_dwg.ps1)."
            }
        }
    } finally {
        if (Test-Path $scriptPath) { Remove-Item $scriptPath -Force }
        Get-ChildItem $Cache -Filter '*_native.dwg' | Remove-Item -Force
    }
    exit 0
}
[void][Reflection.Assembly]::LoadFrom($CadAssembly)
foreach ($name in @('Pitlane_chassis','Pitlane_assembly')) {
    $inputPath = Join-Path $Cache ($name + '.dxf')
    $nativePath = Join-Path $drawingFolder ($name + '.dwg')
    $checkPath = Join-Path $Cache ($name + '_readback.dxf')
    $doc = [ACadSharp.IO.DxfReader]::Read([string]$inputPath,
        [ACadSharp.IO.DxfReaderConfiguration]::new(), $null)
    [ACadSharp.IO.DwgWriter]::Write([string]$nativePath, $doc,
        [ACadSharp.IO.DwgWriterConfiguration]::new(), $null)
    $check = [ACadSharp.IO.DwgReader]::Read([string]$nativePath,
        [ACadSharp.IO.DwgReaderConfiguration]::new(), $null)
    if ($doc.Entities.Count -ne $check.Entities.Count) { throw "Object count mismatch in $name" }
    [ACadSharp.IO.DxfWriter]::Write([string]$checkPath, $check,
        [ACadSharp.IO.DxfWriterConfiguration]::new(), $null)
    Write-Output "$name reopened with $($check.Entities.Count) objects."
}
