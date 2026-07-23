"""Failsafe do motor. Roda como processo separado enquanto o bridge usa a serial.

Bloqueia esperando o processo pai morrer (custo ~0 CPU). Se o pai cair de
qualquer forma — inclusive kill -9 / crash — abre a COM assim que ela é
liberada e manda STOP + MOTOR_SPEED_CTRL(0). Em saída limpa, o bridge mata
este guard antes que ele faça qualquer coisa.

Uso: pythonw lidar_guard.pyw <COMx> <ppid>
"""
import ctypes
import sys
import time

import serial

SYNCHRONIZE = 0x00100000
STOP = bytes([0xA5, 0x25])


def motor_off_cmd():
    req = bytes([0xA5, 0xA8, 0x02, 0, 0])  # MOTOR_SPEED_CTRL rpm=0
    chk = 0
    for b in req:
        chk ^= b
    return req + bytes([chk])


def main():
    port, ppid = sys.argv[1], int(sys.argv[2])
    k32 = ctypes.windll.kernel32
    h = k32.OpenProcess(SYNCHRONIZE, False, ppid)
    if h:
        k32.WaitForSingleObject(h, 600_000)  # pai morreu (ou 10 min de teto)
        k32.CloseHandle(h)
    # pai caiu: a COM leva um instante para ser liberada pelo SO
    for _ in range(20):
        try:
            s = serial.Serial(port, 1_000_000, timeout=1)
        except serial.SerialException:
            time.sleep(0.25)
            continue
        s.write(STOP); s.flush(); time.sleep(0.05)
        s.write(motor_off_cmd()); s.flush(); time.sleep(0.1)
        s.close()
        return
    # porta nunca liberou (outra instância assumiu) — nada a fazer


if __name__ == "__main__":
    main()
