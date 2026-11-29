@echo off
rem Gera planta_eolica.dll (32 bits) para uso no LabVIEW no PC.
rem Requer MinGW com gcc no PATH. Rode a partir da raiz do repositorio.
gcc -std=c99 -O2 -m32 -shared -static-libgcc -o planta_eolica.dll src\planta_eolica.c build\planta_eolica.def -lm
if errorlevel 1 (echo FALHOU & exit /b 1)
echo OK: planta_eolica.dll gerada
objdump -p planta_eolica.dll | findstr "inicializar simular obter resetar carregar"
