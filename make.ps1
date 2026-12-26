# Build and flash the handheld (wiring v6: ESP32-P4-NANO brain + ESP32-S3-CAM hub).
#
#   .\make.ps1 build                    build everything
#   .\make.ps1 build home|games|station|player|doom|hub
#   .\make.ps1 flash COM25              flash everything on the P4 (the P4's USB port)
#   .\make.ps1 flash COM25 home|games|station|player|doom|soundfont
#   .\make.ps1 flash COM23 hub          flash the S3 hub (its USB port marked "USB", not the one marked "COM")
#   .\make.ps1 restore COM25            put Waveshare's original demo back on the P4
param([string]$Action = "build", [string]$Arg1 = "", [string]$Arg2 = "")
$ErrorActionPreference = "Stop"
$root = $PSScriptRoot
$fw = "$root\firmware"
$idf = "$root\esp-idf-p4"
$idf = (Resolve-Path $idf).Path
$venv = "$env:USERPROFILE\.espressif\python_env\idf5.5_py3.12_env\Scripts"
$env:IDF_PYTHON_ENV_PATH = Split-Path $venv
$env:PATH = "$venv;" + (($env:PATH -split ';' | Where-Object { $_ -notmatch 'CMake.bin' }) -join ';')
$env:IDF_PATH = $idf
$ErrorActionPreference = "Continue"      # (the export writes "Activating ..." as an error message)
. "$idf\export.ps1" 2>$null | Out-Null
# the S3 hub needs the Xtensa compiler (the export only adds the P4's RISC-V one)
$xt = Get-ChildItem "$env:USERPROFILE\.espressif\tools\xtensa-esp-elf\esp-14.*\xtensa-esp-elf\bin" -ErrorAction SilentlyContinue | Select-Object -First 1
if ($xt) { $env:PATH = "$($xt.FullName);$env:PATH" }
$ErrorActionPreference = "Continue"

$bins = @{ home = "home"; games = "games"; player = "player"; station = "station"; doom = "doom"; hub = "hub" }
$addr = @{ home = "0x10000"; player = "0x380000"; games = "0x580000"; station = "0x800000"; doom = "0xA00000" }   # (firmware\partitions.csv)
$p4 = @("home", "player", "games", "station", "doom")

if ($Action -eq "build") {
    $list = $p4 + @("hub")
    foreach ($p in $list) {
        if ($Arg1 -ne "" -and $Arg1 -ne $p) { continue }
        if ($p -eq "station") { python "$fw\station\make_codepack.py" }
        Write-Host "=== building $p" -ForegroundColor Cyan
        idf.py -C "$fw\$p" build
        if ($LASTEXITCODE) { Write-Host "=== $p FAILED" -ForegroundColor Red; exit 1 }
    }
    exit 0
}
$port = $Arg1
if ($Action -eq "restore") {
    python -m esptool --chip esp32p4 -p $port -b 921600 write_flash 0x0 "$root\pc\waveshare_demo_full_16MB.bin"
    exit $LASTEXITCODE
}
if ($Action -eq "flash") {
    if ($Arg2 -eq "hub") {
        $b = "$fw\hub\build"
        python -m esptool --chip esp32s3 -p $port -b 921600 write_flash --flash_mode keep 0x0 "$b\bootloader\bootloader.bin" 0x8000 "$b\partition_table\partition-table.bin" 0x10000 "$b\hub.bin"
        exit $LASTEXITCODE
    }
    $files = @()
    if ($Arg2 -eq "" -or $Arg2 -eq "home") {
        $files += "0x2000", "$fw\home\build\bootloader\bootloader.bin", "0x8000", "$fw\home\build\partition_table\partition-table.bin"
        $files += "0xD000", "$fw\home\build\ota_data_initial.bin"
        $files += "0x200000", "$fw\station\main\codepack.bin", "0x2E0000", "$fw\common\emoji\emoji.bin"
    }
    foreach ($p in $p4) {
        $bin = "$fw\$p\build\$($bins[$p]).bin"
        if (($Arg2 -eq "" -or $Arg2 -eq $p) -and (Test-Path $bin)) { $files += $addr[$p], $bin }
    }
    if ($Arg2 -eq "" -or $Arg2 -eq "soundfont") { $files += "0xB40000", "$fw\player\soundfont\TimGM6mb_small.sf2" }
    python -m esptool --chip esp32p4 -p $port -b 921600 write_flash --flash_mode keep --flash_freq keep --flash_size keep @files
    exit $LASTEXITCODE
}
Write-Host "Unknown action $Action (build / flash / restore)"
