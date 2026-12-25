param(
    [string]$Tag = ""
)

$ErrorActionPreference = "Stop"

if ([string]::IsNullOrWhiteSpace($Tag)) {
    $latest = gh release list -R Lexapskov/LathuidNC --limit 1 --json tagName --jq ".[0].tagName" 2>$null
    if ($latest -match '^v?(\d+)\.(\d+)\.(\d+)\.(\d+)$') {
        $Tag = "v$($Matches[1]).$($Matches[2]).$($Matches[3]).$([int]$Matches[4] + 1)"
    } else {
        $Tag = "v4.1.2." + (Get-Date -Format "MMddHHmm")
    }
}

Write-Host "=== 1. Сборка прошивки для wifi_s3_octalPSRAM ($Tag) ===" -ForegroundColor Cyan
pio run -e wifi_s3_octalPSRAM

New-Item -ItemType Directory -Force -Path "release" | Out-Null
Copy-Item ".pio\build\wifi_s3_octalPSRAM\firmware.bin" "release\esp32s3-wifi-octalpsram-firmware.bin" -Force

Write-Host "=== 2. Публикация релиза $Tag на GitHub ===" -ForegroundColor Cyan
gh release create -R Lexapskov/LathuidNC $Tag "release\esp32s3-wifi-octalpsram-firmware.bin" --title $Tag --notes "Local fast build ($Tag)"

Write-Host "=== Готово! Релиз $Tag доступен в Lathe_FigUI ===" -ForegroundColor Green

