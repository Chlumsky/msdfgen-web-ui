@echo off
cd /d "%~dp0"
call emcmake cmake -G Ninja -B build -DCMAKE_BUILD_TYPE=Release || exit /b 1
cmake --build build || exit /b 1
python compose.py
