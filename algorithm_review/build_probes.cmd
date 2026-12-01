@echo off
cd /d C:/Users/jiawe/Desktop/control_point_gen/algorithm_review
call "D:/Program Files/Microsoft Visual Studio/18/Professional/VC/Auxiliary/Build/vcvars64.bat" >nul
cl /nologo /std:c++17 /EHsc /O2 source_probes.cpp /Fe:source_probes.exe
if errorlevel 1 exit /b 1
source_probes.exe