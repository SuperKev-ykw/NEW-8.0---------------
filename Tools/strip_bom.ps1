﻿# 编译前自动去除所有 .c/.h 文件的 UTF-8 BOM
$files = Get-ChildItem -Path $PSScriptRoot\.. -Include "*.c","*.h" -Recurse
$count = 0
foreach ($f in $files) {
    $bytes = [System.IO.File]::ReadAllBytes($f.FullName)
    $stripped = 0
    while ($bytes.Length -ge 3 -and $bytes[0] -eq 0xEF -and $bytes[1] -eq 0xBB -and $bytes[2] -eq 0xBF) {
        $bytes = $bytes[3..($bytes.Length-1)]
        $stripped++
    }
    if ($stripped -gt 0) {
        [System.IO.File]::WriteAllBytes($f.FullName, $bytes)
        $count++
    }
}
if ($count -gt 0) { Write-Host "Stripped BOM from $count files" }
