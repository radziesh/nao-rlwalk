@echo off
rem Builds the bridge and the rlwalk.dll module (VC++ 2010 Express, NAOqi 2.1.4 win32)
cd /d %~dp0
call "C:\Program Files (x86)\Microsoft Visual Studio 10.0\VC\bin\vcvars32.bat" >nul
set F=/nologo /EHsc /MD /O2 /W1 /DWIN32 /DNDEBUG /D_CRT_SECURE_NO_WARNINGS /D_WIN32_WINNT=0x0501 /DBOOST_ALL_DYN_LINK /DNOMINMAX /Ishim /Isdk\include /Foout\
set W=ws2_32.lib
lib /nologo /def:policy.def /machine:x86 /out:out\nao_policy32.lib || exit /b 1
cl %F% bridge.cpp /Feout\bridge.exe /link /LIBPATH:sdk\lib alnaosim.lib alrobotmodel.lib alsimutils.lib alproxies.lib alcommon.lib alvalue.lib alerror.lib qi.lib qitype.lib qimessaging.lib %W% || exit /b 1
cl %F% /FIunistd.h /LD ..\..\rlwalk\main.cpp ..\..\rlwalk\rlwalk.cpp ..\..\rlwalk\core.cpp ..\..\rlwalk\remote.cpp /Feout\rlwalk.dll /link /EXPORT:_createModule /EXPORT:_closeModule /LIBPATH:sdk\lib alcommon.lib alproxies.lib almemoryfastaccess.lib alerror.lib alvalue.lib qi.lib qitype.lib qimessaging.lib pthreadVC2.lib out\nao_policy32.lib %W% || exit /b 1
echo BUILT
