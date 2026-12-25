@echo off
setlocal
set "TASK_ROOT=%~dp0.."
set "TASK_TEST_ROOT=%TASK_ROOT%\recon_hetao"
set "TEMP=%TASK_TEST_ROOT%\build_tmp"
set "TMP=%TEMP%"
if not exist "%TEMP%" mkdir "%TEMP%"
call "C:\Program Files\Microsoft Visual Studio\18\Community\VC\Auxiliary\Build\vcvars64.bat"
if errorlevel 1 exit /b 1
cmake -S "%TASK_ROOT%" -B "%TASK_TEST_ROOT%\build_debug" -G "NMake Makefiles" -DCMAKE_BUILD_TYPE=Debug -DHNUCT_THIRD_PARTY_BUILD=Debug -DBUILD_TESTING=ON
if errorlevel 1 exit /b 1
cmake --build "%TASK_TEST_ROOT%\build_debug" --target HNUCT
exit /b %errorlevel%
