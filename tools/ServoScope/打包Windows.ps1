param(
    [string]$Python = "python",
    [string]$BuildRoot = "$env:LOCALAPPDATA\ServoScopeBuild\package"
)
$ErrorActionPreference = "Stop"
$Source = $PSScriptRoot
$Project = Join-Path $BuildRoot "ServoScope"
New-Item -ItemType Directory -Force -Path $Project | Out-Null
Copy-Item (Join-Path $Source "src") $Project -Recurse -Force
Copy-Item (Join-Path $Source "config") $Project -Recurse -Force
Push-Location $Project
try {
    & $Python -m PyInstaller --noconfirm --clean --onefile --windowed `
        --name ServoScope-O30i --paths (Join-Path $Project "src") `
        --add-data "config;config" --exclude-module tkinter `
        (Join-Path $Project "src\servoscope\main.py")
    if ($LASTEXITCODE -ne 0) { throw "Windows executable build failed" }
    $Output = Join-Path $Source "dist"
    New-Item -ItemType Directory -Force -Path $Output | Out-Null
    Copy-Item "dist\ServoScope-O30i.exe" $Output -Force
    # 固件放在 EXE 旁，方便产线固定版本与核对清单。
    $FirmwareSource = Join-Path $Source "固件\通用程序_ID99"
    if (!(Test-Path (Join-Path $FirmwareSource "固件清单.json"))) {
        $FirmwareSource = Join-Path (Split-Path (Split-Path $Source -Parent) -Parent) "固件输出\Debug\通用程序_ID99"
    }
    if (!(Test-Path (Join-Path $FirmwareSource "固件清单.json"))) { throw "Build generic ID99 Debug firmware first" }
    $FirmwareOutput = Join-Path $Output "固件"
    New-Item -ItemType Directory -Force -Path $FirmwareOutput | Out-Null
    Copy-Item $FirmwareSource $FirmwareOutput -Recurse -Force
} finally {
    Pop-Location
}
