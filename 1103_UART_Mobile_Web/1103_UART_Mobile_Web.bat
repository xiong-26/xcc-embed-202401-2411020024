@echo off
REM 实验七 Keil MDK5 命令行构建脚本（双击或在 CMD 中运行）
REM UV4 路径按本机实际安装位置修改；日志输出到本目录 build.log
set UV4=E:\MDK5\MDK5\UV4\UV4.exe
set PROJ=C:\Users\19267\Desktop\Lab7Build\MDK-ARM\Lab7_Serial_Web.uvprojx
"%UV4%" -j0 -b "%PROJ%" -o "%~dp0build.log"
echo UV4 exit code: %ERRORLEVEL%
echo 请查看 %~dp0build.log
