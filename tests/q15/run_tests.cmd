@echo off
setlocal
call "C:\Program Files\Microsoft Visual Studio\18\Community\VC\Auxiliary\Build\vcvars64.bat" >nul
if errorlevel 1 exit /b 1
pushd "%~dp0"
if not exist build mkdir build
rem C4305 comes from the pre-existing float lookup table's double literals.
cl /nologo /utf-8 /W4 /WX /wd4505 /wd4305 /TC /std:c11 /D__PARAM_H /I mocks /I ..\..\User test_q15.c ..\..\User\foc_drv.c ..\..\User\math_drv.c ..\..\User\Current.c /Fobuild\ /Febuild\test_q15.exe
if errorlevel 1 goto failed
build\test_q15.exe %1
if not "%errorlevel%"=="0" goto failed
popd
exit /b 0
:failed
popd
exit /b 1
