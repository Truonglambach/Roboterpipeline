param([string]$Python = "python")
$ErrorActionPreference = "Stop"
$Here = Split-Path -Parent $MyInvocation.MyCommand.Path
Push-Location $Here
try {
    & $Python -m pip install -r requirements-windows.txt
    if ($LASTEXITCODE -ne 0) { throw "Installation der Build-Abhängigkeiten fehlgeschlagen." }
    & $Python -m PyInstaller --noconfirm --clean --onefile --windowed --noupx --name RoboterImport --collect-all OCP --copy-metadata cadquery-ocp-novtk app.py
    if ($LASTEXITCODE -ne 0) { throw "Windows-Build fehlgeschlagen." }
    Get-FileHash -Algorithm SHA256 dist\RoboterImport.exe
} finally {
    Pop-Location
}
