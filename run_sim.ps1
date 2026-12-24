[CmdletBinding()]
param(
    [ValidateSet('mujoco', 'mock')]
    [string]$Backend = $(if ($env:SIM_BACKEND) { $env:SIM_BACKEND } else { 'mujoco' }),
    [ValidateRange(1, 65535)][int]$Port = 8000
)
$ErrorActionPreference = 'Stop'
Push-Location $PSScriptRoot
try {
    . .\env.ps1
    $probe = [Net.Sockets.TcpListener]::new([Net.IPAddress]::Loopback, $Port)
    try {
        $probe.Server.ExclusiveAddressUse = $true
        $probe.Start()
    } catch {
        throw "Port $Port is unavailable. Choose another port with -Port 8001."
    } finally {
        $probe.Stop()
    }
    if (!(Test-Path .\.venv\Scripts\python.exe)) {
        if (!(Get-Command uv -ErrorAction SilentlyContinue)) { throw 'Install uv and Python 3.11-3.13 on D: first.' }
        uv sync --locked --no-python-downloads
        if ($LASTEXITCODE -ne 0) { throw 'Dependency installation failed.' }
    }
    . .\.venv\Scripts\activate.ps1
    $env:SIM_BACKEND = $Backend.ToLowerInvariant()
    $env:EPISODE_DIR = Join-Path $PSScriptRoot 'logs\episodes'
    Write-Host "Piper X ($env:SIM_BACKEND) | http://127.0.0.1:$Port | Ctrl+C to stop"
    Write-Host "Windows Graphics: select High performance (MX350) for $PSScriptRoot\.venv\Scripts\python.exe"
    & .\.venv\Scripts\python.exe -m uvicorn backend.app:app --host 127.0.0.1 --port $Port --workers 1 --timeout-graceful-shutdown 4 --no-access-log
    if ($LASTEXITCODE -ne 0) { throw "Uvicorn exited with code $LASTEXITCODE" }
} finally {
    Pop-Location
}
