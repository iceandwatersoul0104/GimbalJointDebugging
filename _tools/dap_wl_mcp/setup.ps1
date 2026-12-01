param(
    [string] $RuntimeDirectory,
    [switch] $RegisterCodex
)

$ErrorActionPreference = 'Stop'
$repoDirectory = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '../..')).Path
if (-not $RuntimeDirectory) {
    $RuntimeDirectory = Join-Path (Split-Path -Parent $repoDirectory) '.codex-runtime/dap-wl-mcp'
}
$runtimePath = [IO.Path]::GetFullPath($RuntimeDirectory)
$venvPath = Join-Path $runtimePath 'venv'
$mcpPython = Join-Path $venvPath 'Scripts/python.exe'
if (-not (Test-Path -LiteralPath $mcpPython)) {
    py -3.11 -m venv $venvPath
    if ($LASTEXITCODE -ne 0) { throw '无法创建 Python 3.11 虚拟环境。' }
}
& $mcpPython -m pip --disable-pip-version-check install -r (Join-Path $PSScriptRoot 'requirements.txt')
if ($LASTEXITCODE -ne 0) { throw 'MCP 依赖安装失败。' }
& $mcpPython (Join-Path $repoDirectory '_tools/ensure_pyocd_patch.py')
if ($LASTEXITCODE -ne 0) { throw '隔离环境中的 Horco 兼容补丁未安装。' }

if ($RegisterCodex) {
    $entrypoint = Join-Path $PSScriptRoot 'server.py'
    $existing = codex mcp get dap-wl --json 2>$null
    if ($LASTEXITCODE -eq 0) {
        $configuration = $existing | ConvertFrom-Json
        if ($configuration.transport.command -ine $mcpPython -or
                $configuration.transport.args -notcontains $entrypoint) {
            throw 'dap-wl 名称已被其他配置占用。请先检查 codex mcp get dap-wl。'
        }
    } else {
        codex mcp add dap-wl -- $mcpPython '-B' $entrypoint
        if ($LASTEXITCODE -ne 0) { throw '未能注册 Codex MCP。' }
    }
    $codexDirectory = if ($env:CODEX_HOME) { $env:CODEX_HOME } else {
        Join-Path $env:USERPROFILE '.codex'
    }
    $configPath = Join-Path $codexDirectory 'config.toml'
    if (Test-Path -LiteralPath $configPath) {
        $originalConfig = [IO.File]::ReadAllText($configPath)
        $serverTable = [regex]::Match($originalConfig, '(?ms)^(\[mcp_servers\.dap-wl\]\r?\n)(.*?)(?=^\[|\z)')
        if ($serverTable.Success -and $serverTable.Groups[2].Value -notmatch '(?m)^\s*tool_timeout_sec\s*=') {
            $lineEnd = if ($serverTable.Groups[1].Value.EndsWith("`r`n")) { "`r`n" } else { "`n" }
            $insertAt = $serverTable.Groups[1].Index + $serverTable.Groups[1].Length
            $update = $originalConfig.Insert($insertAt, "tool_timeout_sec = 300$lineEnd")
            $temporaryConfig = Join-Path $codexDirectory ('dap-wl-config-' + [guid]::NewGuid().ToString() + '.tmp')
            try {
                [IO.File]::WriteAllText($temporaryConfig, $update, [Text.UTF8Encoding]::new($false))
                if ([IO.File]::ReadAllText($configPath) -cne $originalConfig) {
                    throw 'Codex config changed concurrently. Run setup again.'
                }
                [IO.File]::Replace($temporaryConfig, $configPath, [NullString]::Value)
            } finally {
                if (Test-Path -LiteralPath $temporaryConfig -PathType Leaf) {
                    Remove-Item -LiteralPath $temporaryConfig
                }
            }
        }
    }
}
Write-Output $mcpPython
