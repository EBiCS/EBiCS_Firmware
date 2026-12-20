set eclipsepath=%~1
set stmpath=%~2
set flashoption=%~3

PATH = %PATH%;C:\arm-gnu-toolchain-15.2.rel1-mingw-w64-i686-arm-none-eabi\bin;%stmpath%\STM32 ST-LINK Utility\ST-LINK Utility;C:\GD32EmbeddedBuilder_1.5.3.31964\GD32EmbeddedBuilder_1.5.3.31964\Tools\Build Tools\2.10-20180103-1919\bin
IF NOT exist Debug (md Debug)
cd Debug
make -f ..\make\Makefile clean

cd..\make
copy *.* ..\Debug
cd ..\Debug
md Drivers\STM32F1xx_HAL_Driver\Src
md startup
md src

copy subdir_drivers.mk Drivers\STM32F1xx_HAL_Driver\Src\subdir.mk
copy subdir_src.mk Src\subdir.mk
copy subdir_startup.mk startup\subdir.mk

copy STLINK_FLASH.ld ..\STM32F103C6Tx_FLASH.ld
copy STLINK_system_stm32f1xx.c ..\Src\system_stm32f1xx.c

make all

ST-LINK_CLI.exe -c SWD -P LishuiFOC_01.hex -V

pause

exit