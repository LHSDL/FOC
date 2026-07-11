$ErrorActionPreference = 'Stop'
New-Item -ItemType Directory -Force -Path build\host-tests | Out-Null

gcc -std=c11 -Wall -Wextra -Werror `
  -ICore\Inc `
  tests\test_serial_protocol.c Core\Src\serial_protocol.c `
  -o build\host-tests\test_serial_protocol.exe

& build\host-tests\test_serial_protocol.exe
