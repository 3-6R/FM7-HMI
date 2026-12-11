# FM7 UART Tools

## STM32 terminal

The NUCLEO-H563ZI ST-LINK virtual COM port is the terminal. On Windows this is
normally COM3. Open it at 115200 baud and use:

```text
help
status
start
stop
pause
advance
prog 1
alarm 6
clear
output 0 1
ping
log
logclear
raw
```

Alarms are printed immediately when they appear and retained in the STM32
terminal alarm ring for 32 entries.

## PC protocol emulator

The Windows dependency-free emulator uses the built-in .NET serial port:

```powershell
powershell -ExecutionPolicy Bypass -File tools/fm7_uart_sim.ps1 -Port COM6
```

It sends `T_STATUS` every 200 ms and decodes `T_CMD`, `T_CYCLE_META`,
`T_CYCLE_STEP`, `T_PROG_DEF`, and `T_ACK` frames.

Python remains optional:

Install pyserial:

```powershell
python -m pip install pyserial
```

Run the emulator with the UART COM port connected to the STM32/ESP32 setup:

```powershell
python tools/fm7_uart_sim.py --port COM6
```

The emulator sends `T_STATUS` every 200 ms and decodes `T_CMD`,
`T_CYCLE_META`, `T_CYCLE_STEP`, `T_PROG_DEF`, and `T_ACK` frames.

Available emulator commands:

```text
status
start
stop
pause
advance
prog 3
alarm 6
clear
ping
quit
```
