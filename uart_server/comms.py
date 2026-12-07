# comms.py
# Name: Communication Manager
# Created by: Max Miller
from collections import deque
import struct
from comm_types import ObjectInfo, Pos

STATUS_SUCCESS = 0x00
STATUS_FAILED = 0x01

# Bytes needed before we know a message's full size (fixed-size messages are already complete)
HEADER_SIZES = {
    0x10:	14,		# Obstacle Encountered
    0x11:	13,		# Auto Move Update
    0x12:	3,		# Auto Scan Update		[ID] [Count]
    0x13:	10,		# Border Detected
    0x14:	3,		# String Message		[ID] [Length]
    0x81:	2,		# Move Relative reply	[ID] [Status]
    0x82:	2,		# Turn Relative reply
    0x83:	2,		# Move To reply
    0x84:	2,		# Return Home reply
    0x85:	2,		# Get Position reply	(+ pose on success)
    0x86:	2,		# Map (Scan) reply
    0x88:	2,		# Get Objects reply		(+ object list on success)
    0x89:	2,		# Get Distance reply	(+ float on success)
    0x96:   2       # Get Arrived message reply   Added by: @mt-davies
}


# Class that controls the communication protocol with the CyBot
# Acts a lot like a queue
class CyBotComms:
    # constructor that creates the internal queue and current byte section
    def __init__(self) -> None:
        self.__queue: deque[bytearray] = deque()
        self.__cur_section: bytearray = bytearray()


    # Load bytes message adding it into the cur_section
    def load_msg(self, data:bytes) -> None:
        # Loop through each byte
        for byte in data:

            # Ignore stray bytes until we see the start of a known message
            if len(self.__cur_section) == 0 and byte not in HEADER_SIZES:
                continue
            
            # Add the byte the the current section array
            self.__cur_section.append(byte)

            # Once we have the whole message, queue it and start the next one
            if len(self.__cur_section) == self.__expected_size():
                self.__queue.append(self.__cur_section.copy())
                self.__cur_section.clear()
    

    # Get the expected size in bytes of a message
    def __expected_size(self) -> int:
        msg = self.__cur_section
        cmdId = msg[0]

        # Not enough bytes yet to know the full size
        if len(msg) < HEADER_SIZES[cmdId]:
            return HEADER_SIZES[cmdId]

        # A failed reply ends right after the status byte
        if cmdId >= 0x80 and msg[1] == STATUS_FAILED:
            return 2

        # [0x12] [Object Count (2 bytes)] [Object list]
        if cmdId == 0x12:
            count = struct.unpack('<H', msg[1:3])[0]
            return 3 + ObjectInfo.size() * count

        # [0x14] [Length (2 bytes)] [String]
        if cmdId == 0x14:
            length = struct.unpack('<H', msg[1:3])[0]
            return 3 + length

        # [0x85] [Status] [X] [Y] [HEADING]
        if cmdId == 0x85:
            return 2 + Pos.size()

        # [0x88] [Status] [Object Count (2 bytes)] [Object list]
        if cmdId == 0x88:

            # Wait for both count bytes before reading the count
            if len(msg) < 4:
                return 4

            count = struct.unpack('<H', msg[2:4])[0]
            return 4 + ObjectInfo.size() * count

        # [0x89] [Status] [Distance]
        if cmdId == 0x89:
            return 6

        return HEADER_SIZES[cmdId]
    
    # Decode an object list
    def __decode_object_list(self, data:bytearray) -> list[ObjectInfo]:
        # [Object Count (2 bytes)] [Object list]
        count = struct.unpack('<H', data[0:2])[0]

        objs = []
        
        # Loop through each object and decode it
        for i in range(count):
            start = 2 + (ObjectInfo.size() * i)
            objs.append(ObjectInfo.decode(data[start : start + ObjectInfo.size()]))

        return objs
    
    # Get the next command in the queue, and remove it from the queue
    def next(self) -> bytearray:
        return self.__queue.popleft()

    # Get the next command in the queue without removing it
    def peek(self) -> bytearray:
        try:
            return self.__queue[0]
        except:
            return bytearray()

    # Peek at the next command id
    def peek_cmd(self) -> int:
        # Nothing queued, so there's no command to peek at
        if self.empty():
            return -1

        return self.peek()[0]

    # Checks if the queue is empty
    def empty(self) -> bool:
        return len(self.__queue) == 0

    # decodes a bytearray into a python tuple representing each of the values including the command ID
    def decode(self, cmd:bytearray) -> tuple:
        # print("Decoding command: ", cmd.hex(' ').upper())
        cmdId = cmd[0]
        
        # [0x10] [Bumper] [X] [Y] [HEADING]
        if cmdId == 0x10:
            c, b, x, y, a = struct.unpack('<BBfff', cmd)
            return struct.unpack('<BBfff', cmd)

        # [0x11] [X] [Y] [HEADING]
        if cmdId == 0x11:
            return struct.unpack('<Bfff', cmd)

        # [0x12] [Object Count (2 bytes)] [Object list]
        if cmdId == 0x12:
            objs = self.__decode_object_list(cmd[1:])
            return cmdId, len(objs), objs
        
        
        # [0x13] [Border X] [Border Y]
        if cmdId == 0x13:
            return struct.unpack('<BBff', cmd)

        # [0x14] [length] [string]
        if cmdId == 0x14:
            length = struct.unpack('<H', cmd[1:3])[0]

            string = ""

            for i in range(length):
                string += chr(cmd[i+3])

            print(f"Received String from CyBot -> {string}")
            return cmdId, string

        # [0x81 - 0x84, 0x86, 0x96] [Status]
        if cmdId in (0x81, 0x82, 0x83, 0x84, 0x86, 0x96):
            return cmdId, cmd[1]

        # [0x85] [Status] [X] [Y] [HEADING]
        if cmdId == 0x85:
            status = cmd[1]

            # A failed reply ends after the status byte
            if status == STATUS_FAILED:
                return cmdId, status

            return cmdId, status, Pos.decode(cmd[2:2 + Pos.size()])

        # [0x88] [Status] [Object Count (2 bytes)] [Object list]
        if cmdId == 0x88:
            status = cmd[1]

            # A failed reply ends after the status byte
            if status == STATUS_FAILED:
                return cmdId, status

            objs = self.__decode_object_list(cmd[2:])
            return cmdId, status, objs

        # [0x89] [Status] [Distance in mm]
        if cmdId == 0x89:
            status = cmd[1]

            # A failed reply ends after the status byte
            if status == STATUS_FAILED:
                return cmdId, status

            return struct.unpack('<BBf', cmd)

        return 0,

    # Decode the next thing in the queue
    def decode_next(self) -> tuple:
        return self.decode(self.next())


    # Conductor -> CyBot commands

    # Encodes a move relative command
    @classmethod
    def encode_move_relative(cls, distance_mm:int) -> bytes:
        # [0x01] [Distance in mm] (signed short)
        return struct.pack('<Bh', 0x01, distance_mm)

    # Encodes a turn relative command
    @classmethod
    def encode_turn_relative(cls, degrees:int) -> bytes:
        # [0x02] [Turn in degrees] (signed short)
        return struct.pack('<Bh', 0x02, degrees)

    # Encode a move to command using the position encode method
    @classmethod
    def encode_move_to(cls, pos:Pos) -> bytes:
        # [0x03] [X] [Y] [HEADING]
        return bytes([0x03]) + pos.encode()

    # Encode a return home command
    @classmethod
    def encode_return_home(cls) -> bytes:
        # [0x04]
        return bytes([0x04])

    # Encode a get position command
    @classmethod
    def encode_get_position(cls) -> bytes:
        # [0x05]
        return bytes([0x05])

    # Encode a start scan command
    @classmethod
    def encode_scan(cls) -> bytes:
        # [0x06]
        return bytes([0x06])

    # Encode get objects command
    @classmethod
    def encode_get_objects(cls) -> bytes:
        # [0x08]
        return bytes([0x08])

    # Encode get distance ahead command
    @classmethod
    def encode_get_distance(cls) -> bytes:
        # [0x09]
        return bytes([0x09])

    # Encode send done command
    @classmethod
    def encode_send_done(cls) -> bytes: 
        # [0x67]
        return bytes([0x67])


    # Conductor -> CyBot update acknowledgements

    # Encode acknowledgement message
    @classmethod
    def encode_ack(cls, updateId:int, status:int = STATUS_SUCCESS) -> bytes:
        # [0x90 - 0x93] [Status], the ack ID is the update ID + 0x80
        return bytes([updateId + 0x80, status])



# Testing Communication handling
# Only runs if this file is being directly executed
if __name__ == "__main__":
    test = CyBotComms()

    # bumper on both at (100.0mm, 200.0mm, 90.0 degrees)
    test.load_msg(bytes.fromhex("10 03"))
    test.load_msg(bytes(Pos(100, 200, 90).encode()))


    # scan update with 2 objects (count is 2 bytes, LSB first)
    test.load_msg(bytes.fromhex("12 02 00"))
    test.load_msg(bytes(ObjectInfo(1, 90, 22, 20, 10, Pos(10, 20, 0), Pos(20, 30, 40)).encode()))
    test.load_msg(bytes(ObjectInfo(4, 180, 360, 200, 100, Pos(10, 20, 0), Pos(20, 30, 40)).encode()))

    # scan update with no objects
    test.load_msg(bytes.fromhex("12 00 00"))

    # stray bytes should be ignored
    test.load_msg(bytes.fromhex("FF EE"))

    # move relative succeeded, turn relative failed
    test.load_msg(bytes.fromhex("81 00 82 01"))

    # get position succeeded at (1.0mm, 2.0mm, 3.0 degrees)
    test.load_msg(bytes.fromhex("85 00"))
    test.load_msg(bytes(Pos(1, 2, 3).encode()))

    # get objects failed, then succeeded with 1 object
    test.load_msg(bytes.fromhex("88 01"))
    test.load_msg(bytes.fromhex("88 00 01 00"))
    test.load_msg(bytes(ObjectInfo(7, 45, 300, 280, 50, Pos(50, 60, 0), Pos(0, 0, 0)).encode()))

    # get distance succeeded with 425mm
    test.load_msg(bytes.fromhex("89 00"))
    test.load_msg(struct.pack('<f', 425.0))


    while not test.empty():
        # print(test.peek().hex(' ').upper())
        # test.next()
        print(f"{test.decode_next()}")
    print(ObjectInfo(1, 90, 22, 20, 10, Pos(10, 20, 0), Pos(20, 30, 40)).encode().hex(' ').upper())

    # Encoders (move forward 20mm should be 01 14 00)
    print(f"Move Relative:  {CyBotComms.encode_move_relative(20).hex(' ').upper()}")
    print(f"Turn Relative:  {CyBotComms.encode_turn_relative(-45).hex(' ').upper()}")
    print(f"Move To:        {CyBotComms.encode_move_to(Pos(100, 200, 90)).hex(' ').upper()}")
    print(f"Return Home:    {CyBotComms.encode_return_home().hex(' ').upper()}")
    print(f"Get Position:   {CyBotComms.encode_get_position().hex(' ').upper()}")
    print(f"Scan:           {CyBotComms.encode_scan().hex(' ').upper()}")
    print(f"Get Objects:    {CyBotComms.encode_get_objects().hex(' ').upper()}")
    print(f"Get Distance:   {CyBotComms.encode_get_distance().hex(' ').upper()}")
    print(f"Ack 0x12:       {CyBotComms.encode_ack(0x12).hex(' ').upper()}")
