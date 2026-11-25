# Builds and runs the PC tests with the Visual Studio compiler.
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path "$PSScriptRoot\..\..").Path
$vs = & "${env:ProgramFiles(x86)}\Microsoft Visual Studio\Installer\vswhere.exe" -latest -property installationPath -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64
if (-not $vs) { throw 'Visual Studio C++ tools not found' }
$out = "$root\build\host"
New-Item -ItemType Directory -Force $out | Out-Null
$bat = "$out\build.cmd"
@"
@call "$vs\VC\Auxiliary\Build\vcvars64.bat" >nul || exit /b 1
cl /nologo /W4 /O2 /Fo"$out\\" /Fe"$out\test_step_clock.exe" "$root\tests\host\test_step_clock.c" "$root\src\step_clock.c" || exit /b 1
"@ | Set-Content $bat
& cmd /c $bat
if ($LASTEXITCODE) { exit 1 }
& "$out\test_step_clock.exe"
exit $LASTEXITCODE
