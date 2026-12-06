param(
    [switch]$RegisterCodex
)

$ErrorActionPreference = 'Stop'
$scriptDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$repoRoot  = Split-Path -Parent (Split-Path -Parent $scriptDir)
$venvPy    = 'E:\RM\.codex-runtime\dap-wl-mcp\venv\Scripts\python.exe'
$fallbackPy = 'C:\Users\18603\.dsh\dsh-runtimes\dsh-primary-runtime\dependencies\python\python.exe'

if (Test-Path $venvPy) {
    $py = $venvPy
} elseif (Test-Path $fallbackPy) {
    $py = $fallbackPy
} else {
    $py = (Get-Command python).Source
}

Write-Host "Checking dependencies in: $py"
& $py -m pip install --quiet pyserial numpy mcp pydantic

$serverPath = Join-Path $scriptDir 'server.py'
Write-Host "MCP Server ready:"
Write-Host "  Command : $py"
Write-Host "  Args    : -B `"$serverPath`""

if ($RegisterCodex) {
    $codex = Get-Command codex -ErrorAction SilentlyContinue
    if ($codex) {
        & codex mcp add rm-autotune -- $py -B $serverPath
        Write-Host "Registered MCP server 'rm-autotune' in Codex."
    } else {
        Write-Warning "codex CLI not found in PATH; configure stdio command manually using the paths above."
    }
}
