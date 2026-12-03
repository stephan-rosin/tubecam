# Restarts Rhino 8 with a Grasshopper definition open and waits until the cordyceps MCP server listens.
# Usage: tools/restart-rhino.ps1 [-GhFile <path>]. See docs/agents/rhino-verification.md.
# Kills any running Rhino without saving.
param(
    [string] $GhFile = (Join-Path $PSScriptRoot '..\samples\cell.gh'),
    [string] $RhinoExe = 'C:\Program Files\Rhino 8\System\Rhino.exe',
    [int] $Port = 26929,
    [int] $TimeoutSeconds = 120
)

# Dialogs that are known to be harmless and block Grasshopper loading. Only these are confirmed;
# any other modal dialog is left for a human.
$KnownDialogTitles = @('Rhino 8 Karamba3D compatibility problem')

Add-Type -AssemblyName UIAutomationClient, UIAutomationTypes
$ErrorActionPreference = 'Stop'

$GhFile = (Resolve-Path $GhFile).Path

Get-Process Rhino -ErrorAction SilentlyContinue | Stop-Process -Force -Confirm:$false
while (Get-Process Rhino -ErrorAction SilentlyContinue) { Start-Sleep -Milliseconds 300 }

$script = "_-Grasshopper _Document _Open `"`"$GhFile`"`" _Enter"
$rhino = Start-Process $RhinoExe -ArgumentList '/nosplash', "/runscript=`"$script`"" -PassThru

function Confirm-KnownDialog {
    $root = [System.Windows.Automation.AutomationElement]::RootElement
    foreach ($title in $KnownDialogTitles) {
        $cond = New-Object System.Windows.Automation.PropertyCondition(
            [System.Windows.Automation.AutomationElement]::NameProperty, $title)
        $win = $root.FindFirst([System.Windows.Automation.TreeScope]::Descendants, $cond)
        if (-not $win) { continue }
        $okCond = New-Object System.Windows.Automation.AndCondition(
            (New-Object System.Windows.Automation.PropertyCondition(
                [System.Windows.Automation.AutomationElement]::ControlTypeProperty,
                [System.Windows.Automation.ControlType]::Button)),
            (New-Object System.Windows.Automation.PropertyCondition(
                [System.Windows.Automation.AutomationElement]::NameProperty, 'OK')))
        $ok = $win.FindFirst([System.Windows.Automation.TreeScope]::Descendants, $okCond)
        if ($ok) {
            $ok.GetCurrentPattern([System.Windows.Automation.InvokePattern]::Pattern).Invoke()
            Write-Output "Confirmed dialog: $title"
        }
    }
}

$deadline = (Get-Date).AddSeconds($TimeoutSeconds)
$listening = $false
while ((Get-Date) -lt $deadline) {
    Confirm-KnownDialog
    $listening = (Test-NetConnection 127.0.0.1 -Port $Port -WarningAction SilentlyContinue).TcpTestSucceeded
    if ($listening) { break }
    Start-Sleep -Seconds 1
}

# The dialog may still appear after the port opens if another plug-in loads late.
$grace = (Get-Date).AddSeconds(10)
while ((Get-Date) -lt $grace) { Confirm-KnownDialog; Start-Sleep -Seconds 1 }

if ($listening) { Write-Output "cordyceps listening on port $Port (Rhino pid $($rhino.Id))" }
else { Write-Output "cordyceps did not open port $Port within $TimeoutSeconds s"; exit 1 }
