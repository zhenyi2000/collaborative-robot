@echo off
rem build.bat - PC unit tests for the ZDT CAN driver library
rem C++03 gate: same flag set as the AC5 (Keil) compile, zero warnings required
setlocal
set GXX=D:\mingw64\bin\g++.exe
set FLAGS=-std=c++03 -fno-exceptions -fno-rtti -Wall -Wextra
cd /d "%~dp0"

"%GXX%" %FLAGS% -I. -I..\driver test_proto.cpp ..\driver\zdt_proto.cpp mock_hal_can.cpp -o test_proto.exe
if errorlevel 1 goto fail
.\test_proto.exe
if errorlevel 1 goto fail

"%GXX%" %FLAGS% -I. -I..\driver test_driver.cpp ..\driver\zdt_driver.cpp ..\driver\zdt_proto.cpp mock_hal_can.cpp -o test_driver.exe
if errorlevel 1 goto fail
.\test_driver.exe
if errorlevel 1 goto fail

"%GXX%" %FLAGS% -I. -I..\driver -I..\joint test_joint.cpp ..\joint\joint_axis.cpp ..\driver\zdt_driver.cpp ..\driver\zdt_proto.cpp mock_hal_can.cpp -o test_joint.exe
if errorlevel 1 goto fail
.\test_joint.exe
if errorlevel 1 goto fail

echo ALL TESTS PASSED
exit /b 0

:fail
echo BUILD OR TEST FAILED
exit /b 1
