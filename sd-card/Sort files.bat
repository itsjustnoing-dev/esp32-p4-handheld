@echo off
rem Double-click me (on the SD card, in the PC): puts loose files into the right folders.
rem   songs -> music   pictures -> pictures   .txt -> texts   .py -> code   .mjpeg -> videos
rem   .mp4 / .mov / .mkv ... stay in "inputs": the device checks them itself at the next start.
rem Nothing is deleted or overwritten: a file with the same name gets " (2)" added.
title Sort files on the SD card
set "SDROOT=%~dp0"
set "SELF=%~nx0"
powershell -NoProfile -ExecutionPolicy Bypass -Command "$t = Get-Content -LiteralPath '%~f0' -Raw; iex ($t -split ('#' + 'PS' + '#'))[1]"
echo.
pause
exit /b

#PS#
$root = $env:SDROOT.TrimEnd('\')
$self = $env:SELF
$rules = [ordered]@{
    'music'    = 'mp3 wav mid midi flac m4a ogg aac opus'
    'pictures' = 'png jpg jpeg bmp gif webp'
    'texts'    = 'txt md'
    'code'     = 'py'
    'videos'   = 'mjpeg mjpg'
    'inputs'   = 'mp4 m4v mov mkv avi webm wmv flv 3gp'
}
$where = @{}
foreach ($k in $rules.Keys) { foreach ($e in $rules[$k].Split(' ')) { $where[".$e"] = $k } }
$keep = @($self, 'READ ME.txt')

function Get-FreeName($dir, $name) {
    $p = Join-Path $dir $name
    if (-not (Test-Path -LiteralPath $p)) { return $p }
    $b = [IO.Path]::GetFileNameWithoutExtension($name); $x = [IO.Path]::GetExtension($name)
    for ($i = 2; ; $i++) { $p = Join-Path $dir "$b ($i)$x"; if (-not (Test-Path -LiteralPath $p)) { return $p } }
}

Write-Host "Sorting the files on $root ..." -ForegroundColor Cyan
$count = [ordered]@{}; $same = 0; $left = 0
$files = @(Get-ChildItem -LiteralPath $root -File -Force) + @(Get-ChildItem -LiteralPath (Join-Path $root 'inputs') -File -Force -ErrorAction SilentlyContinue)
foreach ($f in $files) {
    if ($f.Attributes -band [IO.FileAttributes]'Hidden, System') { continue }
    if ($f.DirectoryName.TrimEnd('\') -eq $root -and $keep -contains $f.Name) { continue }
    $to = $where[$f.Extension.ToLower()]
    if (-not $to) { if ($f.DirectoryName.TrimEnd('\') -eq $root) { $left++ }; continue }
    $dir = Join-Path $root $to
    if ($f.DirectoryName.TrimEnd('\') -eq $dir.TrimEnd('\')) { continue }       # already in the right place
    New-Item -ItemType Directory -Force $dir | Out-Null
    $old = Join-Path $dir $f.Name
    if ((Test-Path -LiteralPath $old) -and (Get-Item -LiteralPath $old).Length -eq $f.Length) {
        $same++; continue                                                       # the same file is already there: leave this one
    }
    try {
        Move-Item -LiteralPath $f.FullName -Destination (Get-FreeName $dir $f.Name) -ErrorAction Stop
        $count[$to] = 1 + [int]$count[$to]
    } catch { Write-Host "  could not move $($f.Name): $($_.Exception.Message)" -ForegroundColor Red }
}

Write-Host ""
if ($count.Count -eq 0) { Write-Host "Nothing to sort: everything is already in its folder." -ForegroundColor Green }
foreach ($k in $count.Keys) {
    if ($k -eq 'inputs') { Write-Host ("  {0,4} videos  -> inputs  (the device checks them at the next start)" -f $count[$k]) }
    else { Write-Host ("  {0,4} files   -> {1}" -f $count[$k], $k) }
}
$vids = @(Get-ChildItem -LiteralPath (Join-Path $root 'inputs') -File -ErrorAction SilentlyContinue | Where-Object { $where[$_.Extension.ToLower()] -eq 'inputs' }).Count
if ($vids) { Write-Host "`n  $vids videos are waiting in inputs. The device converts them when needed (that can take a while)." -ForegroundColor Yellow }
if ($same) { Write-Host "  $same files were already in their folder (same name and size): they were left where they were." -ForegroundColor Yellow }
if ($left) { Write-Host "  $left files of a type I don't know were left alone." -ForegroundColor Yellow }
Write-Host "`nDone. Nothing was deleted." -ForegroundColor Green
