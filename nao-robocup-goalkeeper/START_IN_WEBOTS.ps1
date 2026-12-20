Set-Location $PSScriptRoot
$world=(Resolve-Path '.\webots\worlds\clean_keeper_max_sidestep.wbt').Path
$exe=Join-Path $env:LOCALAPPDATA 'Programs\Webots\msys64\mingw64\bin\webots.exe'
if (-not (Test-Path $exe)) { throw "Cannot find Webots at: $exe" }
& $exe $world
