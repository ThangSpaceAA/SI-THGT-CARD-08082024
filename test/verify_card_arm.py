"""Card-only ARM regression checks. Run from the card project after pio run.
Needs Python unicorn 2.x and arm-none-eabi-nm. No hardware connection.
The mock UART layout matches STM32duino 1.9.0 and the pinned PlatformIO build.
"""
import functools
import operator
from pathlib import Path
import shutil
import struct
import subprocess
import sys

sys.path.insert(0, ".pio/hostcheck")
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS, UC_HOOK_CODE
from unicorn.arm_const import UC_ARM_REG_SP, UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2

base = Path(".pio/build/bluepill_f103c8/firmware")
tool = shutil.which("arm-none-eabi-nm")
if not tool:
    tool = next((Path.home()/".platformio/packages").glob("toolchain-gccarmnoneeabi*/bin/arm-none-eabi-nm*"))
symbols = {}
for line in subprocess.check_output([tool, "-C", base.with_suffix(".elf")], text=True).splitlines():
    parts = line.split(maxsplit=2)
    if len(parts) == 3 and ")::" not in parts[2]:
        symbols[parts[2].split("(")[0]] = int(parts[0], 16)
image = base.with_suffix(".bin").read_bytes()
FLASH = 0x08000000
RAM = 0x20000000
EXIT = FLASH + 65520

def frame(cmd, payload):
    data = bytes([len(payload), cmd]) + payload
    return b"$M>" + data + bytes([functools.reduce(operator.xor, data)])

def config(imei, phase, delay):
    return struct.pack("<32sIBBBBB", b"Si-DC%08X" % imei, imei, phase, 0, 0, 1, delay)

def reply(phase):
    return frame(5, bytes([phase]))

class Card:
    def __init__(self, saved=config(111, 1, 7), uid=(1,2,3)):
        self.u = u = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        u.mem_map(FLASH, 65536)
        u.mem_write(FLASH, image)
        u.mem_map(0x1ffff000, 4096)
        u.mem_write(0x1ffff7e8,struct.pack("<III",*uid))
        u.mem_map(RAM, 0x5000)
        u.mem_write(RAM, image[symbols["_sidata"] - FLASH:])
        self.rom = saved
        self.writes = 0
        self.rx = bytearray()
        self.tx = bytearray()
        self.now = 1500
        self.pin = 0
        self.feedback = 0
        self.busy = False
        self.bad_read = False
        def ptr(addr, value):
            u.mem_write(addr, struct.pack("<I", value))
        com, port, table = symbols["cardCom"], symbols["cardComPort"], RAM + 0x2000
        ptr(com, port)
        ptr(port, table)
        ptr(table, symbols["HardwareSerial::write"] | 1)
        ptr(table+8, symbols["HardwareSerial::available"] | 1)
        ptr(table+12, symbols["HardwareSerial::read"] | 1)
        ptr(com+12, 1)
        ptr(com+16, symbols["mtfc_card_com_event_handler"] | 1)
        for name in ("HardwareSerial::available", "HardwareSerial::read", "HardwareSerial::write",
                     "SerialFlashChip::read", "SerialFlashChip::write", "SerialFlashChip::eraseBlock",
                     "SerialFlashChip::ready", "digitalRead", "delay", "millis", "mtfc_read_sensor"):
            addr = symbols[name]
            u.hook_add(UC_HOOK_CODE, self.mock, name, begin=addr, end=addr)
        u.mem_write(symbols["storageAvailable"], b"\1")
        if self.call("mtfc_memory_startup_load") == 0:
            u.mem_write(symbols["mtfc_card_installed"], b"\1")

    def mock(self, u, pc, size, name):
        x, y, z = [u.reg_read(k) for k in (UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2)]
        if name == "HardwareSerial::available": x = len(self.rx)
        if name == "HardwareSerial::read": x = self.rx.pop(0)
        if name == "HardwareSerial::write":
            self.tx.append(y)
            x = 1
        if name == "SerialFlashChip::ready": x = int(not self.busy)
        if name == "SerialFlashChip::eraseBlock":
            assert x == 0
            self.rom = b"\xff" * 41
        if name == "SerialFlashChip::write":
            assert x == 0 and z == 41
            self.rom = bytes(u.mem_read(y,z))
            self.writes += 1
        if name == "SerialFlashChip::read":
            assert x == 0 and z == 41
            u.mem_write(y, self.rom if not self.bad_read else self.rom[:40]+b"\xfe")
        if name == "digitalRead": x = self.pin
        if name == "millis": x = self.now
        if name == "delay": self.now += x
        if name == "mtfc_read_sensor": x = self.feedback
        u.reg_write(UC_ARM_REG_R0, x)
        u.reg_write(UC_ARM_REG_PC, u.reg_read(UC_ARM_REG_LR))

    def call(self, name, arg=0):
        u = self.u
        u.reg_write(UC_ARM_REG_SP, RAM + 0x4ff0)
        u.reg_write(UC_ARM_REG_LR, EXIT | 1)
        u.reg_write(UC_ARM_REG_R0, arg)
        u.emu_start(symbols[name] | 1, EXIT, count=300000)
        assert u.reg_read(UC_ARM_REG_PC) == EXIT, name
        return u.reg_read(UC_ARM_REG_R0)

    def run(self, data=b"", pin=0, ticks=12):
        self.pin = pin
        self.rx.extend(data)
        for _ in range(ticks):
            self.call("mtfc_read_mode_active")
            self.call("mspSerial::isr_event", symbols["cardCom"])
            self.call("mtfc_card_data_processing")
            self.now += 1

    def sensor(self, out, read):
        self.feedback = read
        wk = symbols["mtfc_wk"]
        self.u.mem_write(wk, bytes([out, 0, 0, 0, 0, 0]))
        self.u.mem_write(symbols["mtfc_sys_flag"]+1, b"\1")
        self.call("mtfc_sensor_detect_processing", wk)
        self.run()

saved = config(111,1,7)
target = config(111,2,7)
A = frame(3,target)
B = frame(3,config(222,1,9))
R = frame(2,b"\1")
T = frame(51,bytes([1,6,0,0,0]))
def check(label, cond):
    if not cond: raise AssertionError(label)
    print("PASS", label)

c = Card()
c.run(R)
check("boot and read", c.tx == frame(2,saved))
c = Card()
c.run(A+R)
check("write then read, same receive batch", c.tx == reply(2)+frame(2,target) and c.rom == target)
c = Card(c.rom)
c.run(R)
check("reboot preserved configuration", c.tx == frame(2,target))
c = Card()
c.run(B)
check("foreign IMEI", not c.tx and c.rom == saved)
c.run(A,pin=1)
c.run(frame(3,b"Si-DC"))
check("CS high then short write", not c.tx and not c.writes)
c.run(A[:-1]+bytes([A[-1]^1]))
check("checksum", not c.tx and not c.writes)
c.run(A[:17]+A)
check("truncated then intact", c.tx == reply(2) and c.rom == target)
c = Card()
c.run(A[:9],ticks=1)
c.now += 150
c.run(A)
check("partial timeout", c.tx == reply(2) and c.rom == target)
c = Card()
c.run(A[:12],ticks=1)
c.run(A[12:])
check("normal split packet", c.tx == reply(2))
c = Card()
c.run(A+frame(3,config(111,3,4))+R)
check("two addressed writes in order", c.writes==2 and c.tx == reply(2)+reply(3)+frame(2,config(111,3,4)))
c = Card()
c.run(A+T)
check("other phase timing does not cancel write", c.tx == reply(2) and c.rom == target)
c = Card()
c.run(T, pin=1)
check("timing broadcast saved silently", not c.tx and c.rom == config(111,1,6))
c.run(frame(3,saved))
check("same phase retains delay, no redundant erase", c.writes == 1 and c.rom[40]==6)
c = Card()
c.run(frame(3,config(111,9,7)))
check("invalid phase", not c.writes and c.tx == reply(255))
c = Card()
c.run(frame(3,b"X"*32+target[32:]))
check("local SN preserved", c.rom == target)
c = Card()
c.bad_read = True
c.run(A)
check("bad readback on last byte", c.tx == reply(255) and c.u.mem_read(symbols["mtfc_card_config"],41) == saved)
c = Card()
c.run(A,ticks=1)
c.busy = True
lamps = bytes([1,4])+bytes(47)
c.run(frame(0,lamps),ticks=2)
check("XVD processed during flash, no early ACK", not c.tx and c.u.mem_read(symbols["mtfc_card_data_ouput"],17) == lamps[:17])
c.busy = False
c.run(pin=1)
check("no ACK after CS released", not c.tx and c.rom==target)
for out, read in [(0x11,0x11),(0x11,4),(0x11,12),(0x2c,0x11),(0x2c,12),(0,31)]:
    c = Card()
    c.sensor(out,read)
    sms = c.u.mem_read(symbols["mtfc_sensor_pkg"]+6,48)
    check("sensor %02x/%02x no spontaneous write/read/delete" % (out,read),
          0 in sms and not c.tx and not c.writes and c.rom == saved)

c = Card()
c.run(A+frame(3,config(111,3,9)),ticks=1)
c.run(pin=1,ticks=1)
c.run(pin=0)
check("queued slot request cancelled across CS release/reselect", c.rom==target and c.writes==1 and not c.tx)
c = Card()
c.run(A,ticks=1)
c.busy=True
c.now+=2050
c.run()
check("Flash timeout reports failure and keeps current RAM config",
      c.tx == reply(255) and c.u.mem_read(symbols["mtfc_card_config"],41)==saved)
c = Card()
c.run(frame(0,lamps[:17])+frame(0,bytes(16)))
check("legacy 17-byte XVD handled and short frame ignored",c.u.mem_read(symbols["mtfc_card_data_ouput"],17)==lamps[:17])
c = Card()
c.run(frame(51,b"\x01\x05")+frame(51,b"\x00\x04\0\0\0")+frame(2,b"")+frame(3,target+b"\x00"))
check("wrong lengths and phase zero broadcast",not c.tx and not c.writes)
c = Card()
c.run(frame(51,bytes([2,8,0,0,0])),pin=1)
c.run(A)
check("delay applied to correct phase",c.rom == config(111,2,8))
c = Card()
c.run(b"".join(frame(3,config(111,i,7)) for i in range(1,9)),ticks=30)
check("eight pending requests in order",c.tx == b"".join(reply(i) for i in range(1,9)) and c.rom[36]==8)
c = Card()
c.run(frame(0,b"$M>"+bytes(46))+R)
check("header bytes inside XVD ignored",c.tx==frame(2,saved))
c = Card()
c.run(frame(99,bytes(255))+R)
check("maximum length frame followed by read",c.tx==frame(2,saved))
c = Card()
c.run(frame(3,config(111,0,0)))
check("disable phase without deleting ID",c.rom==config(111,0,0) and c.tx==reply(0))
c = Card()
c.run(frame(4,b"\1"),pin=1)
check("ignore delete unless selected",c.rom==saved and not c.tx)
c = Card(b"X"*41)
c.run(R)
check("invalid identity not silently replaced",not c.tx and not c.writes)

c = Card(bytes([255])*41)
c.run(R)
check("blank Flash initialized with stable identity", c.writes==1 and c.rom.startswith(b"Si-DC") and c.rom[36:] == bytes(5) and c.tx==frame(2,c.rom))
d = Card(c.rom)
d.run(R)
check("unconfigured card survives reboot", d.tx == c.tx and not d.writes)

