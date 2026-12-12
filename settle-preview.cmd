@echo off
setlocal
pushd "%~dp0" || exit /b 1
if not exist "build\Release\delivery.exe" (
    echo Build the Release target first: cmake --build build --config Release --target delivery
    pause
    popd
    exit /b 1
)
"build\Release\delivery.exe" --scene delivery --playtest --replay tests/replays/settle_preview.txt --set order.dist_min=50 --set order.dist_max=60 --set swarm.enabled=0 --set cars.enabled=0 %*
set "result=%errorlevel%"
popd
exit /b %result%
