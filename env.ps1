if ($PSScriptRoot -notlike 'D:\*') { throw 'Project must be on D:' }
$env:PIP_CACHE_DIR = 'D:\cache\pip'
$env:UV_CACHE_DIR = 'D:\cache\uv'
$env:NPM_CONFIG_CACHE = 'D:\cache\npm'
$env:HF_HOME = 'D:\cache\huggingface'
$env:TEMP = $env:TMP = Join-Path $PSScriptRoot '.tmp'
$env:OPENBLAS_NUM_THREADS = $env:OMP_NUM_THREADS = '1'
$env:PYTHONDONTWRITEBYTECODE = '1'
[void][IO.Directory]::CreateDirectory($env:TEMP)
