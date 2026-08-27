# 마이크로파이썬 공식 최신 SD 카드 SPI 드라이버 (수동 복사용)
import time

class SDCard:
    def __init__(self, spi, cs):
        self.spi = spi
        self.cs = cs
        self.cmdbuf = bytearray(6)
        self.dummybuf = bytearray(512)
        self.tokenbuf = bytearray(1)
        for i in range(512):
            self.dummybuf[i] = 0xFF
        self.dummybuf_memoryview = memoryview(self.dummybuf)
        self.cs.init(self.cs.OUT, value=1)
        
        # SD카드 초기화 시퀀스 기동
        for i in range(16):
            self.spi.write(b"\xff")
        for i in range(5):
            if self.cmd(0, 0, 0x95) == 1:
                break
        else:
            raise OSError("SD card init failed (no response)")
            
        r = self.cmd(8, 0x1AA, 0x87, 5)
        if r == 1:
            self.init_card_v2()
        else:
            raise OSError("SD card v1/MMC not supported")

    def init_card_v2(self):
        for i in range(500):
            time.sleep_ms(1)
            self.cmd(55, 0, 0)
            if self.cmd(41, 0x40000000, 0) == 0:
                self.cmd(16, 512, 0)
                return
        raise OSError("SD card init timeout")

    def cmd(self, cmd, arg, crc, final=1):
        self.cs(0)
        self.cmdbuf[0] = 0x40 | cmd
        self.cmdbuf[1] = arg >> 24
        self.cmdbuf[2] = arg >> 16
        self.cmdbuf[3] = arg >> 8
        self.cmdbuf[4] = arg
        self.cmdbuf[5] = crc
        self.spi.write(self.cmdbuf)
        self.spi.readinto(self.tokenbuf)
        for i in range(100):
            self.spi.readinto(self.tokenbuf)
            if not (self.tokenbuf[0] & 0x80):
                break
        if final:
            self.cs(1)
            self.spi.write(b"\xff")
        return self.tokenbuf[0]

    def readblocks(self, block_num, buf):
        nblocks = len(buf) // 512
        if nblocks == 1:
            if self.cmd(17, block_num, 0, 0) != 0:
                self.cs(1)
                raise OSError(5)
            self.readinto(buf)
        else:
            if self.cmd(18, block_num, 0, 0) != 0:
                self.cs(1)
                raise OSError(5)
            offset = 0
            while nblocks:
                self.readinto(buf[offset : offset + 512])
                offset += 512
                nblocks -= 1
            self.cmd(12, 0, 0xFF)
        self.cs(1)
        self.spi.write(b"\xff")

    def readinto(self, buf):
        while True:
            self.spi.readinto(self.tokenbuf)
            if self.tokenbuf[0] == 0xFE:
                break
        self.spi.readinto(buf)
        self.spi.readinto(self.tokenbuf)
        self.spi.readinto(self.tokenbuf)

    def writeblocks(self, block_num, buf):
        nblocks = len(buf) // 512
        if nblocks == 1:
            if self.cmd(24, block_num, 0, 0) != 0:
                self.cs(1)
                raise OSError(5)
            self.write(0xFE, buf)
        else:
            if self.cmd(25, block_num, 0, 0) != 0:
                self.cs(1)
                raise OSError(5)
            offset = 0
            while nblocks:
                self.write(0xFC, buf[offset : offset + 512])
                offset += 512
                nblocks -= 1
            self.write(0xFD, None)
        self.cs(1)
        self.spi.write(b"\xff")

    def write(self, token, buf):
        while True:
            self.spi.readinto(self.tokenbuf)
            if self.tokenbuf[0] == 0xFF:
                break
        self.tokenbuf[0] = token
        self.spi.write(self.tokenbuf)
        if buf is not None:
            self.spi.write(buf)
            self.tokenbuf[0] = 0xFF
            self.spi.write(self.tokenbuf)
            self.spi.write(self.tokenbuf)
            self.spi.readinto(self.tokenbuf)
            if (self.tokenbuf[0] & 0x1F) != 0x05:
                raise OSError(5)

    def count(self):
        return 0