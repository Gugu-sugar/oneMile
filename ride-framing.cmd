@echo off
setlocal
pushd "%~dp0" || exit /b 1
if not exist "build\Release\delivery.exe" (
    echo Build the Release target first: cmake --build build --config Release --target delivery
    pause
    popd
    exit /b 1
)
"build\Release\delivery.exe" --scene city --framing %*
set "result=%errorlevel%"
popd
exit /b %result%
