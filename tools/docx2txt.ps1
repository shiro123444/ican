#Requires -Version 5.1
<#
.SYNOPSIS  把 docx 里的文字抽成 txt（忽略图片）。
#>
param(
  [Parameter(Mandatory = $true)][string[]]$Docx,
  [Parameter(Mandatory = $true)][string]$OutDir
)
Add-Type -AssemblyName System.IO.Compression.FileSystem
if (-not (Test-Path -LiteralPath $OutDir)) { New-Item -ItemType Directory -Path $OutDir -Force | Out-Null }

foreach ($d in $Docx) {
  if (-not (Test-Path -LiteralPath $d)) { Write-Host "缺失: $d"; continue }
  $zip = [System.IO.Compression.ZipFile]::OpenRead($d)
  try {
    $entry = $zip.Entries | Where-Object { $_.FullName -eq 'word/document.xml' }
    if (-not $entry) { Write-Host "无 document.xml: $d"; continue }
    $sr = New-Object System.IO.StreamReader($entry.Open(), [System.Text.Encoding]::UTF8)
    $xml = $sr.ReadToEnd(); $sr.Close()
  } finally { $zip.Dispose() }

  $t = $xml -replace '<w:tab[^>]*/>', "`t"
  $t = $t -replace '</w:p>', "`r`n"
  $t = $t -replace '<w:br[^>]*/>', "`r`n"
  $t = $t -replace '<[^>]+>', ''
  $t = $t -replace '&lt;', '<' -replace '&gt;', '>' -replace '&amp;', '&' -replace '&quot;', '"' -replace '&apos;', "'"
  $t = $t -replace '(\r\n){3,}', "`r`n`r`n"

  $name = [System.IO.Path]::GetFileNameWithoutExtension($d)
  $parent = Split-Path -Leaf (Split-Path -Parent $d)
  $out = Join-Path $OutDir ("{0}__{1}.txt" -f $parent, $name)
  $t | Set-Content -LiteralPath $out -Encoding UTF8
  Write-Host ("OK  {0}  ({1:N0} 字符)  ->  {2}" -f $d, $t.Length, $out)
}
