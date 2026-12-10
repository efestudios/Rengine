@echo off
rem Rengine derleme ve test betigi. .NET SDK gerekir: https://dotnet.microsoft.com/download
cd /d "%~dp0"
where dotnet >nul 2>nul
if errorlevel 1 (
  echo .NET SDK bulunamadi. https://dotnet.microsoft.com/download adresinden kurun.
  exit /b 1
)
dotnet build src\Rengine.Snow\Rengine.Snow.csproj -c Release -nologo -v q
if errorlevel 1 (
  echo Derleme basarisiz.
  exit /b 1
)
dotnet run --project tests\Rengine.Tests -c Release
if errorlevel 1 (
  echo Testler basarisiz.
  exit /b 1
)
echo.
echo Hazir. DLL dosyalari:
echo   src\Rengine\bin\Release\netstandard2.0\Rengine.dll
echo   src\Rengine.Snow\bin\Release\netstandard2.0\Rengine.Snow.dll
