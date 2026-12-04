@echo off
setlocal
call "C:\Program Files\Microsoft Visual Studio\18\Community\VC\Auxiliary\Build\vcvars64.bat" >nul
if errorlevel 1 exit /b 1
pushd "%~dp0"
if not exist build mkdir build
cl /nologo /W4 /WX /TC /std:c11 /I mocks /I ..\..\Core\Inc test_mt6701.c ..\..\Core\Src\mt6701.c /Fobuild\ /Febuild\test_mt6701.exe
if errorlevel 1 goto failed
build\test_mt6701.exe
if errorlevel 1 goto failed
popd
exit /b 0
:failed
popd
exit /b 1
