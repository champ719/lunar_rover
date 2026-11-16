$ErrorActionPreference = 'Continue'

Write-Output '===== 1. ExecutionPolicy ====='
Get-ExecutionPolicy -List | Format-Table -AutoSize | Out-String

Write-Output '===== 2. Profile ====='
Write-Output ("PROFILE = " + $PROFILE)
Write-Output ("Exists  = " + (Test-Path -LiteralPath $PROFILE))
$profileContent = Get-Content -Raw -LiteralPath $PROFILE -ErrorAction SilentlyContinue
Write-Output ("Content = " + ($profileContent -replace "`r?`n", ' | '))

Write-Output '===== 3. PSReadLine ====='
Get-Module -ListAvailable PSReadLine | Select-Object Name, Version, Path | Format-Table -AutoSize | Out-String

Write-Output '===== 4. conpty / OpenConsole ====='
$oc = Join-Path $env:SystemRoot 'System32\OpenConsole.exe'
Write-Output ("OpenConsole exists = " + (Test-Path $oc))
if (Test-Path $oc) { Write-Output ((Get-Item $oc).VersionInfo.FileVersion) }
Write-Output ("OS Build = " + [System.Environment]::OSVersion.Version)

Write-Output '===== 5. PSModulePath ====='
$env:PSModulePath -split ';' | ForEach-Object { Write-Output ("  " + $_) }

Write-Output '===== 6. Terminal env vars ====='
Get-ChildItem env: | Where-Object { $_.Name -match 'TERM|SHELL|PSModule|VSCODE' } |
    Sort-Object Name | ForEach-Object { Write-Output ("  " + $_.Name + " = " + $_.Value) }

Write-Output '===== 7. VS Code settings (terminal related) ====='
$settingsFiles = @(
    (Join-Path $env:APPDATA 'Code\User\settings.json'),
    'c:\stm32\lunar_rover\.vscode\settings.json'
)
foreach ($f in $settingsFiles) {
    Write-Output ("--- " + $f)
    if (Test-Path $f) {
        Get-Content $f | Select-String -Pattern 'terminal|profile|shell' -CaseSensitive:$false
    } else {
        Write-Output '  (missing)'
    }
}

Write-Output '===== 8. workspace tasks.json shell/args ====='
$t = 'c:\stm32\lunar_rover\.vscode\tasks.json'
if (Test-Path $t) { Get-Content -Raw $t } else { Write-Output '(missing)' }

Write-Output '===== 9. Language-mode default shells ====='
Write-Output ("ComSpec      = " + $env:ComSpec)
Write-Output ("PSModulePath = " + $env:PSModulePath.Split(';')[0])

Write-Output '===== 10. Resolve jabba ====='
Write-Output ("jabba.ps1 exists = " + (Test-Path 'C:\Users\gilgamesh\.jabba\jabba.ps1'))
Write-Output ("node             = " + (Get-Command node -ErrorAction SilentlyContinue).Source)
Write-Output ("npm              = " + (Get-Command npm -ErrorAction SilentlyContinue).Source)

Write-Output '===== DONE ====='
