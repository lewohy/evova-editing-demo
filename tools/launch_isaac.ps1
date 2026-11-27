# Launch Isaac Sim with the EVOVA Demo extension (opens scenes/drive.usda and the control panel).
#
# The project root holds an isaac-sim junction (not in git) that points to the Isaac Sim install folder,
# so project files such as .vscode/settings.json refer to Isaac Sim by a relative path.
# On first run, or when the junction points nowhere, a folder picker asks for the install folder (the one with isaac-sim.bat)
# and the junction is created. Run with -ChangePath to pick the folder again.
# Isaac Sim itself is started from the real install path, not through the junction, so its deep internal paths
# do not get the long project path in front of them.
#
# This file is ASCII only: Windows PowerShell 5.1 misreads non-ASCII text in BOM-less UTF-8 files.

param(
    [switch]$ChangePath
)

$ErrorActionPreference = "Stop"

$ProjectRoot = Split-Path -Parent $PSScriptRoot
$IsaacLink = Join-Path $ProjectRoot "isaac-sim"
$ExtFolder = Join-Path $ProjectRoot "exts"
$ExtensionId = "evova.demo"
# Code server on port 8226 (VS Code and the agent sandbox send code through it). The app .kit file leaves it off,
# and only --enable turns it on.
$CodeServerId = "isaacsim.code_editor.python_server"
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

# Returns the junction's target, or $null when there is no junction. Throws if a real folder or file is in the way.
function Get-LinkTarget {
    $item = Get-Item -LiteralPath $IsaacLink -Force -ErrorAction SilentlyContinue
    if (-not $item) {
        return $null
    }
    if ($item.LinkType -ne "Junction") {
        throw "$IsaacLink exists but is not a junction. Move it away and run again."
    }
    return [string]($item.Target | Select-Object -First 1)
}

function Set-Link([string]$Target) {
    if (Get-LinkTarget) {
        # Deleting a junction removes only the link, never the folder it points to.
        [System.IO.Directory]::Delete($IsaacLink)
    }
    New-Item -ItemType Junction -Path $IsaacLink -Target $Target | Out-Null
}

$IsaacPath = Get-LinkTarget
if ($ChangePath -or -not (Test-IsaacFolder $IsaacPath)) {
    $IsaacPath = Select-IsaacFolder
    Set-Link $IsaacPath
}

Write-Host "Isaac Sim : $IsaacPath (linked at $IsaacLink)"
Write-Host "Extension : $ExtensionId ($ExtFolder), $CodeServerId"
Start-Process -FilePath ([System.IO.Path]::Combine($IsaacPath, $Launcher)) `
    -ArgumentList @("--ext-folder", "`"$ExtFolder`"", "--enable", $ExtensionId, "--enable", $CodeServerId) `
    -WorkingDirectory $IsaacPath
