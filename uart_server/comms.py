"""Communication Protocol"""
from collections import deque
import struct
from comm_types import ObjectInfo, Pos

# Conductor -> CyBot Commands (command_id, expected size in bytes)
CYBOT_CMD_TYPES = {
    0x01: 3,		# Move Relative
    0x02: 3,		# Turn Relative
    0x03: 13,		# Move To
    0x04: 1,		# Return Home
    0x05: 1,		# Get Position
    0x06: 1,		# Map (Scan)
    0x08: 1,		# Get Objects
    0x09: 1			# Get Distance in Front
}

# CyBot -> Conductor Commands size in bytes
CONDUCTOR_CMD_TYPES = {
    0x10: 	14,		# Obstacle encountered (CyBot)
    0x11: 	13,		# Auto Move Update (CyBot)
    0x12: 	-1,		# Auto Scan Update (CyBot)
    0x13:	9		# Border Detected
}

class CyBotComms:
    def __init__(self) -> None:
        self.__queue: deque[bytearray] = deque()
        self.__reading_cmd: bool = False
        self.__cur_cmd: int = 0x00
        self.__bytes_left: int = 0
        self.__cur_section: bytearray = bytearray()
        self.__obj_size_wait: bool = False


    def load_msg(self, data:bytes) -> None:

        for byte in data:
            
            # Add the byte to the current section
            self.__cur_section.append(byte)
            
            # For debugging
            # print(f"LOADING: {self.__cur_section.hex(' ').upper()}")

            # If we're not already reading a command, then start reading the next one
            if not self.__reading_cmd:
                if byte in CONDUCTOR_CMD_TYPES:
                    self.__reading_cmd = True
                    self.__cur_cmd = byte
                    
                    # Write the number of bytes remaining, minus 1 since we've already read the first byte (the command id)
                    self.__bytes_left = CONDUCTOR_CMD_TYPES[byte] - 1
                
                    # Handle "scan update" differently since we don't know how many objects there will be
                    if self.__cur_cmd == 0x12:
                        self.__obj_size_wait = True
     
                continue
            
   
            if self.__cur_cmd == 0x12 and self.__obj_size_wait:
                # There are 44 bytes per object, and this byte defines the number of objects to expect
                self.__bytes_left = 44 * byte
                self.__obj_size_wait = False
                continue

            self.__bytes_left -= 1


            # print(f"LOADING: {self.__cur_section.hex(' ').upper()}")


            if self.__bytes_left <= 0:
                self.__queue.append(self.__cur_section.copy())
                self.__cur_section.clear()
                self.__cur_cmd = 0x00
                self.__reading_cmd = False

    def next(self) -> bytearray:
        return self.__queue.popleft()

    def peek(self) -> bytearray:
        try:
            return self.__queue[0]
        except:
            return bytearray()

    def peek_cmd(self) -> int:
        return self.peek()[0]

    def empty(self) -> bool:
        return len(self.__queue) == 0

    def decode(self, cmd:bytearray) -> tuple:
        # print("Decoding command: ", cmd.hex(' ').upper())
        cmdId = cmd[0]
        
        # [0x10] [Bumper] [X] [Y] [HEADING]
        if cmdId == 0x10:
            return struct.unpack('<BBfff', cmd)

        # [0x11] [X] [Y] [HEADING]
        if cmdId == 0x11:
            return struct.unpack('<Bfff', cmd)

        # [0x12] [Object count] [Object list]
        if cmdId == 0x12:
            c = cmd[1]
            
            objs = []
            for i in range(c):
                start = 2 + (44 * i)
                # print(cmd[start: start + 45].hex(' ').upper())
                objs.append(ObjectInfo.decode(cmd[start: start + 44]))
   
            return cmdId, c, objs
        
        
        # [0x13] [Border X] [Border Y]
        if cmdId == 0x13:
            return struct.unpack('<Bff', cmd)
            

        return 0,

    def decode_next(self) -> tuple:
        return self.decode(self.next())



if __name__ == "__main__":
    test = CyBotComms()

    # bumper on both at (100.0mm, 200.0mm, 90.0 degrees)
    test.load_msg(bytes.fromhex("10 03"))
    test.load_msg(bytes(Pos(100, 200, 90).encode()))

    
    test.load_msg(bytes.fromhex("12 02"))
    test.load_msg(bytes(ObjectInfo(1, 90, 22, 20, 10, Pos(10, 20, 0), Pos(20, 30, 40)).encode()))
    test.load_msg(bytes(ObjectInfo(4, 180, 36, 20, 10, Pos(10, 20, 0), Pos(20, 30, 40)).encode()))
    

    while not test.empty():
        # print(test.peek().hex(' ').upper())
        # test.next()
        print(f"{test.decode_next()}")
    print(ObjectInfo(1, 90, 22, 20, 10, Pos(10, 20, 0), Pos(20, 30, 40)).encode().hex(' ').upper())
