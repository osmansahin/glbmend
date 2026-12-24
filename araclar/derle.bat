@echo off
rem Configures and builds with the Visual Studio 2022 Build Tools (6 jobs, below-normal priority).
setlocal
set "VS=%ProgramFiles(x86)%\Microsoft Visual Studio\2022\BuildTools"
call "%VS%\VC\Auxiliary\Build\vcvars64.bat" >nul
set "PATH=%VS%\Common7\IDE\CommonExtensions\Microsoft\CMake\CMake\bin;%VS%\Common7\IDE\CommonExtensions\Microsoft\CMake\Ninja;%PATH%"
cd /d "%~dp0.."
if not exist build\build.ninja cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release || exit /b 1
start "" /b /wait /belownormal ninja -C build -j 6 %*
exit /b %errorlevel%
