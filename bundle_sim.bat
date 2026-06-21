@echo off
setlocal

:: --- CONFIGURATION ---
set "JAR_NAME=Voltec-2026-Rebuilt.jar"
set "SOURCE_JNI=build\jni\release"
set "SOURCE_JAR=build\libs\%JAR_NAME%"
set "OUTPUT_DIR=RobotSim"

:: --- CHECKS ---
if not exist "%SOURCE_JAR%" (
    echo [ERROR] JAR file not found at: %SOURCE_JAR%
    echo Please run './gradlew build' or run the simulation once to generate it.
    pause
    exit /b
)

if not exist "%SOURCE_JNI%" (
    echo [ERROR] JNI folder not found at: %SOURCE_JNI%
    echo Please run './gradlew simulateJava' once to extract the native libraries.
    pause
    exit /b
)

:: --- CLEANUP & CREATE ---
echo [1/4] Cleaning old %OUTPUT_DIR%...
if exist "%OUTPUT_DIR%" rd /s /q "%OUTPUT_DIR%"
mkdir "%OUTPUT_DIR%"

:: --- COPY FILES ---
echo [2/4] Copying Robot Code...
copy "%SOURCE_JAR%" "%OUTPUT_DIR%\" >nul

echo [3/4] Copying Native Libraries (JNI)...
mkdir "%OUTPUT_DIR%\jni"
xcopy "%SOURCE_JNI%\*" "%OUTPUT_DIR%\jni\" /E /I /Y /Q >nul

:: --- GENERATE RUNNER ---
echo [4/4] Creating portable launcher...
(
    echo @echo off
    echo title FRC Robot Simulation
    echo echo Starting Simulation...
    echo set "PATH=%%CD%%\jni;%%PATH%%"
    echo set HALSIM_EXTENSIONS=halsim_ds_socket
    echo :: Use system java. Adjust path below if specific Java version is needed.
    echo C:\Users\Public\wpilib\2026\jdk\bin\java -Djava.library.path=jni -Dfile.encoding=UTF-8 -jar %JAR_NAME%
    echo pause
) > "%OUTPUT_DIR%\run_sim.bat"

echo.
echo ========================================================
echo  SUCCESS! 
echo  Portable simulation created in folder: %OUTPUT_DIR%
echo ========================================================
pause