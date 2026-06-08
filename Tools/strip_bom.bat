﻿@echo off
powershell -Command "Get-ChildItem ..\ -Include *.c,*.h -Recurse | ForEach-Object { $b=[System.IO.File]::ReadAllBytes($_.FullName); $s=0; while ($b.Length-ge3 -and $b[0]-eq0xEF -and $b[1]-eq0xBB -and $b[2]-eq0xBF){$b=$b[3..($b.Length-1)];$s++} if($s-gt0){[System.IO.File]::WriteAllBytes($_.FullName,$b);Write-Host('Fixed: '+$_.Name)} }"
