$python = Join-Path $PSScriptRoot '.venv\Scripts\python.exe'
if (!(Test-Path -LiteralPath $python)) { $python = 'python' }
& $python -I -X utf8 (Join-Path $PSScriptRoot 'rcc\__main__.py') @args
exit $LASTEXITCODE
