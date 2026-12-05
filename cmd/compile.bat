@echo off
setlocal
cd /d "%~dp0.."

for /f "usebackq tokens=1,* delims==" %%A in (".env") do set "%%A=%%~B"
call "%AEROVIZ_REPO_PATH%\poetry\load_env.bat"
call "C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvars64.bat" || goto end
set DISTUTILS_USE_SDK=1

"%PYTHON_ENV_DIR%\Scripts\python.exe" setup.py build_ext --inplace || goto end

copy /Y "src\HesaiLidar_driver_wrapper.cp313-win_amd64.pyd" "%AEROVIZ_REPO_PATH%\aeroviz\sensors\hesai\" || goto end
echo Copied HesaiLidar_driver_wrapper.cp313-win_amd64.pyd to %AEROVIZ_REPO_PATH%\aeroviz\sensors\hesai

:end
pause
