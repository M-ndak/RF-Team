# Downloads and unpacks the RFUAV recordings this project uses. Safe to stop and run again: it carries on where it stopped.
param(
    [string]$Folder = "D:\Drone Datasets",
    [string[]]$Only,                      # e.g. -Only "FLYSKY FS I6X"
    [switch]$DeleteArchives,              # remove each .rar once it is unpacked
    [switch]$Yes,
    [string]$Base = "https://huggingface.co/datasets/kitofrank/RFUAV/resolve/main"
)
$ErrorActionPreference = "Stop"
$ProgressPreference = "SilentlyContinue"

# Most important first. All were recorded in the 2.4 GHz band. Mavic 3 Pro, Avata 2 and FPV Combo are left out: they are 5.8 GHz.
$sets = @(
    @("FLYSKY FS I6X", 1.57, "FlySky AFHDS 2A, same family as the FS-i6"),
    @("DJI MINI4 PRO", 4.95, "newest DJI link (O4)"),
    @("DJI MINI3",     6.48, "DJI"),
    @("FLYSKY EL 18",  1.84, "FlySky, newer protocol"),
    @("FLYSKY NV 14",  1.64, "FlySky, newer protocol"),
    @("FUTABA T14SG",  2.65, "Futaba"),
    @("FUTABA T10J",   1.67, "Futaba"),
    @("FUTABA T16IZ",  1.77, "Futaba"),
    @("FUTABA T18SZ",  1.84, "Futaba"),
    @("FRSKY X14",     2.08, "FrSky"),
    @("FRSKY X20R",    2.11, "FrSky"),
    @("JUMPER T14",    2.01, "ExpressLRS radio")
)
if ($Only) { $Only = @($Only | ForEach-Object { $_ -split "," } | ForEach-Object { $_.Trim() }); $sets = @($sets | Where-Object { $Only -contains $_[0] }) }
if (-not $sets) { Write-Host "Nothing matches -Only. Use the names exactly as listed in this file."; exit 1 }

function Get-FreeGB($path) { [math]::Round(([IO.DriveInfo]::new([IO.Path]::GetPathRoot([IO.Path]::GetFullPath($path)))).AvailableFreeSpace / 1e9, 1) }

$root = [IO.Path]::GetPathRoot($Folder)
if ($root -and -not (Test-Path $root)) {
    Write-Host "This computer has no $root drive. Choose another folder, for example:"
    Write-Host '  .\get_datasets.bat -Folder "C:\Drone Datasets"'
    exit 1
}
$out = Join-Path $Folder "RFUAV"
New-Item -ItemType Directory -Force -Path $out | Out-Null

# an unpacker for .rar files
$7z = @("$env:ProgramFiles\7-Zip\7z.exe", "${env:ProgramFiles(x86)}\7-Zip\7z.exe") | Where-Object { Test-Path $_ } | Select-Object -First 1
if (-not $7z) { $c = Get-Command 7z -ErrorAction SilentlyContinue; if ($c) { $7z = $c.Source } }
if (-not $7z) {
    Write-Host "7-Zip is needed to unpack the files. Install it with this command, then run this again:"
    Write-Host "  winget install --id 7zip.7zip -e"
    exit 1
}

$todo = @($sets | Where-Object { -not (Test-Path (Join-Path $out "$($_[0])\.done")) })
$gb = ($todo | ForEach-Object { $_[1] } | Measure-Object -Sum).Sum
Write-Host ("To download: {0} recordings, about {1:N1} GB. Free on this drive: {2} GB. Unpacked files need more space again." -f $todo.Count, $gb, (Get-FreeGB $out))
$todo | ForEach-Object { Write-Host ("  {0,-15} {1,5} GB  {2}" -f $_[0], $_[1], $_[2]) }
if ($todo.Count -eq 0) { Write-Host "Everything is already here."; exit 0 }
if (-not $Yes) { if ((Read-Host "Start? (y/n)") -notmatch "^y") { exit 0 } }

$failed = @()
foreach ($s in $todo) {
    $name = $s[0]
    $rar = Join-Path $out "$name.rar"
    $part = "$rar.part"
    $dir = Join-Path $out $name
    Write-Host "`n=== $name"
    if (-not (Test-Path $rar)) {
        $have = if (Test-Path $part) { (Get-Item $part).Length / 1e9 } else { 0 }
        if ((Get-FreeGB $out) -lt ($s[1] - $have + 1)) { Write-Host "Not enough free space. Skipped."; $failed += $name; continue }
        $url = "$Base/" + [uri]::EscapeDataString("$name.rar")
        & curl.exe -L --fail --retry 20 --retry-delay 5 --connect-timeout 30 -C - -o $part $url
        if ($LASTEXITCODE -ne 0) { Write-Host "Download stopped (curl error $LASTEXITCODE). Run this again to carry on."; $failed += $name; continue }
        Move-Item -Force $part $rar
    }
    $size = 0.0
    & $7z l -slt $rar | Where-Object { $_ -match "^Size = (\d+)" } | ForEach-Object { $size += [double]($_ -replace "^Size = ", "") }
    $size = $size / 1e9
    if ($size -gt 0 -and (Get-FreeGB $out) -lt ($size + 2)) {
        Write-Host ("Unpacking needs {0:N1} GB, but only {1} GB is free. The .rar is kept." -f $size, (Get-FreeGB $out)); $failed += $name; continue
    }
    Write-Host ("Unpacking, {0:N1} GB..." -f $size)
    & $7z x -y -bso0 -bsp1 "-o$dir" $rar
    if ($LASTEXITCODE -ne 0) {
        Move-Item -Force $rar "$rar.bad"
        Write-Host "Unpacking failed, so the download is probably damaged. It was renamed to $name.rar.bad. Run this again to download it afresh."; $failed += $name; continue
    }
    Set-Content -Path (Join-Path $dir ".done") -Value (Get-Date -Format s)
    if ($DeleteArchives) { Remove-Item $rar }
    Write-Host "Ready."
}
Write-Host ""
if ($failed) { Write-Host "Not finished: $($failed -join ', ')"; exit 1 }
Write-Host "All done. In the app, set the folder to: $Folder"
