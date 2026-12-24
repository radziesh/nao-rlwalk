@echo off
rem Builds client\bin\naoqi_link.exe (VC++ 2010 Express, NAOqi SDK 2.1.4 win32 in webots\naoqi\sdk)
cd /d %~dp0
call "C:\Program Files (x86)\Microsoft Visual Studio 10.0\VC\bin\vcvars32.bat" >nul
if not exist bin mkdir bin
set S=..\webots\naoqi\sdk
cl /nologo /EHsc /MD /O2 /W1 /DWIN32 /DNDEBUG /D_CRT_SECURE_NO_WARNINGS /D_WIN32_WINNT=0x0501 /DBOOST_ALL_DYN_LINK /DNOMINMAX /I%S%\include /Fobin\ naoqi_link.cpp /Febin\naoqi_link.exe /link /LIBPATH:%S%\lib alcommon.lib alproxies.lib alerror.lib alvalue.lib qi.lib qitype.lib qimessaging.lib || exit /b 1
echo BUILT
