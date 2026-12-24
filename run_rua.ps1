[CmdletBinding()]
param(
    [Parameter(Mandatory, Position=0)][string]$Prompt,
    [ValidateSet('robot','dev')][string]$Mode='robot'
)
$ErrorActionPreference = 'Stop'
Push-Location $PSScriptRoot
try {
    . .\env.ps1
    & .\.venv\Scripts\python.exe -B -E -s -X utf8 .\skills\piperx-rua\launch.py $Mode $Prompt
    if ($LASTEXITCODE -ne 0) { throw "Codex launcher returned $LASTEXITCODE" }
} finally {
    Pop-Location
}
