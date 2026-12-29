@echo off
setlocal EnableExtensions DisableDelayedExpansion
cd /d "%~dp0" || exit /b 1
set "stage=locating the Android Studio JBR or JAVA_HOME"
set "SPOTTER_JDK=%ProgramFiles%\Android\Android Studio\jbr"
if not exist "%SPOTTER_JDK%\bin\javac.exe" set "SPOTTER_JDK=%JAVA_HOME%"
if not exist "%SPOTTER_JDK%\bin\javac.exe" goto fail
set "stage=locating RobotCore 12.0.0 and Gson 2.11.0 in the Gradle cache"
set "CACHE=%USERPROFILE%\.gradle\caches"
if defined GRADLE_USER_HOME set "CACHE=%GRADLE_USER_HOME%\caches"
set "CORE="
set "GSON="
for /r "%CACHE%\8.13\transforms" %%j in (RobotCore-12.0.0-runtime*.jar) do set "CORE=%%j"
for /r "%CACHE%\modules-2\files-2.1\com.google.code.gson\gson" %%j in (gson-2.11.0.jar) do if exist "%%j" set "GSON=%%j"
if not defined CORE goto fail
if not defined GSON goto fail
set "SRC=..\..\TeamCode\src\main\java\org\firstinspires\ftc\teamcode\training"
set "stage=creating private compiler output"
set "OUT="
for /f %%i in ('powershell.exe -NoProfile -NonInteractive -Command "[guid]::NewGuid().ToString()"') do set "OUT=build\launch-%%i"
if not defined OUT goto fail
mkdir "%OUT%" || goto fail
set "stage=compiling Spotter with JDK 21"
set "CP=%OUT%;%CORE%;%GSON%"
"%SPOTTER_JDK%\bin\javac.exe" -cp "%CP%" -encoding UTF-8 -d "%OUT%" "%SRC%\Shot.java" "%SRC%\ShotGeometry.java" "%SRC%\ShotCurve.java" "%SRC%\ShotDetector.java" "%SRC%\ShotLog.java" "%SRC%\ShotAdvisor.java" "%SRC%\SpotterServer.java" Mouth.java Practice.java Spotter.java
if errorlevel 1 goto fail
if /i "%~1"=="test" goto test
set "stage=running Spotter"
"%SPOTTER_JDK%\bin\java.exe" -ea -cp "%CP%" Spotter
if errorlevel 1 goto fail
exit /b 0
:test
"%SPOTTER_JDK%\bin\javac.exe" -cp "%CP%" -encoding UTF-8 -d "%OUT%" PracticeCheck.java
if errorlevel 1 exit /b 1
"%SPOTTER_JDK%\bin\java.exe" -ea -cp "%CP%" PracticeCheck
if errorlevel 1 exit /b 1
node browser-check.cjs
exit /b %errorlevel%
:fail
echo Spotter failed while %stage%. See the error above. 1>&2
if "%~1"=="" pause
exit /b 1
