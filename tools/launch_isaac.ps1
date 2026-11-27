# Launch Isaac Sim with the EVOVA Demo extension (opens scenes/demo.usda and the control panel).
#
# On first run a folder picker asks for the Isaac Sim install folder (the one with isaac-sim.bat).
# The choice is saved to tools/isaac_path.local.txt (not in git, it differs per PC).
# Run with -ChangePath to pick the folder again.
#
# This file is ASCII only: Windows PowerShell 5.1 misreads non-ASCII text in BOM-less UTF-8 files.

param(
    [switch]$ChangePath
)

$ErrorActionPreference = "Stop"

$ProjectRoot = Split-Path -Parent $PSScriptRoot
$ConfigFile = Join-Path $PSScriptRoot "isaac_path.local.txt"
$ExtFolder = Join-Path $ProjectRoot "exts"
$ExtensionId = "evova.demo"
$Launcher = "isaac-sim.bat"

function Test-IsaacFolder([string]$Path) {
    # Join-Path fails when the drive no longer exists (for example after moving the install), so combine with .NET.
    return $Path -and (Test-Path -LiteralPath ([System.IO.Path]::Combine($Path, $Launcher)))
}

function Select-IsaacFolder {
    Add-Type -AssemblyName System.Windows.Forms
    while ($true) {
        $dialog = New-Object System.Windows.Forms.FolderBrowserDialog
        $dialog.Description = "Select the Isaac Sim install folder (contains $Launcher)"
        $dialog.ShowNewFolderButton = $false
        if ($dialog.ShowDialog() -ne [System.Windows.Forms.DialogResult]::OK) {
            throw "Cancelled: no Isaac Sim folder selected."
        }
        if (Test-IsaacFolder $dialog.SelectedPath) {
            return $dialog.SelectedPath
        }
        [System.Windows.Forms.MessageBox]::Show(
            "$Launcher was not found in:`n$($dialog.SelectedPath)`n`nPlease select the Isaac Sim install folder.",
            "EVOVA Demo"
        ) | Out-Null
    }
}

$IsaacPath = $null
if (-not $ChangePath -and (Test-Path $ConfigFile)) {
    $IsaacPath = (Get-Content $ConfigFile -Raw).Trim()
}
if (-not (Test-IsaacFolder $IsaacPath)) {
    $IsaacPath = Select-IsaacFolder
    Set-Content -Path $ConfigFile -Value $IsaacPath -Encoding ASCII
}

Write-Host "Isaac Sim : $IsaacPath"
Write-Host "Extension : $ExtensionId ($ExtFolder)"
Start-Process -FilePath (Join-Path $IsaacPath $Launcher) `
    -ArgumentList @("--ext-folder", "`"$ExtFolder`"", "--enable", $ExtensionId) `
    -WorkingDirectory $IsaacPath
