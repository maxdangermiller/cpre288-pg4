"""Communication Protocol"""
from collections import deque
import struct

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
		self.__obj_remaining: int = 0


	def load_msg(self, data:bytes) -> None:

		for byte in data:
			# print(f"0x{byte:X}")
			if not self.__reading_cmd:
				if byte in CONDUCTOR_CMD_TYPES:
					self.__reading_cmd = True
					self.__cur_cmd = byte
					self.__bytes_left = CONDUCTOR_CMD_TYPES[byte]
     
					# self.__cur_section += byte << (8 * self.__bytes_left)
					self.__cur_section.append(byte)
					self.__bytes_left -= 1

					print(f"LOADING: {self.__cur_section.hex(' ').upper()}")

				
					# Handle "scan update" differently since we don't know how many objects there will be
					if self.__cur_cmd == 0x12:
						self.__obj_remaining = -1
     
				continue


			if self.__cur_cmd == 0x12 and self.__obj_remaining == -1:
				self.__obj_remaining = byte

			# print(f"Command found of: 0x{self.__cur_cmd:X}")
			self.__bytes_left -= 1
   
			# self.__cur_section += byte << (8 * self.__bytes_left)
			self.__cur_section.append(byte)


			print(f"LOADING: {self.__cur_section.hex(' ').upper()}")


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
			bumper = int.from_bytes(cmd[1:2], byteorder='big')
			x = struct.unpack('!f', cmd[2:6])[0]
			y = struct.unpack('!f', cmd[6:10])[0]
			h = struct.unpack('!f', cmd[10:14])[0]
			
			return cmdId, bumper, x, y, h

		# [0x11] [X] [Y] [HEADING]
		if cmdId == 0x11:
			x = struct.unpack('!f', cmd[1:5])[0]
			y = struct.unpack('!f', cmd[5:9])[0]
			h = struct.unpack('!f', cmd[9:13])[0]
   
			return cmdId, x, y, h

		# [0x12] [Object count] [Object list]
		if cmdId == 0x12:
			x = struct.unpack('!f', cmd[1:5])[0]
			y = struct.unpack('!f', cmd[5:9])[0]
			h = struct.unpack('!f', cmd[9:13])[0]
   
			return cmdId, x, y, h
			

		return 0,

	def decode_next(self) -> tuple:
		return self.decode(self.next())



if __name__ == "__main__":
	test = CyBotComms()

	# bumper on both at (100.0mm, 200.0mm, 90.0 degrees)
	test.load_msg(bytes.fromhex("10 03 42c80000 43480000 42b40000 01"))

	test.load_msg(bytes.fromhex("10 03 42c80000 "))
	test.load_msg(bytes.fromhex("43480000 42b40000"))
	test.load_msg(bytes.fromhex("01"))

	while not test.empty():
		print(f"{test.decode_next()}")
