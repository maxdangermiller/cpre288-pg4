import socket
import threading
from collections import deque
import numpy as np
import sys


class CybotUART:
	def __init__(self, host, port):

		self.HOST = host
		self.PORT = port

		self.cliff_detected = None
		self.cybot_pos = (0, 0, 0)
		self.map_listen = False
		self.auto_mode = False
		self.data_stack = deque()

	def receive_messages(self):
		pending = ""
		while True:
			try:
				raw_data = self.cybot_socket.recv(1028)
				if not raw_data:
					print("\nDisconnected from server.")
					break
			except (ConnectionResetError, OSError):
				break

			lines = (pending + raw_data.decode()).split("\n")
			pending = lines.pop()
			for line in lines:
				line = line.rstrip("\r")
				if line in ("CLIFF 0", "CLIFF 1"):
					detected = line == "CLIFF 1"
					if detected != self.cliff_detected:
						print(line)
					self.cliff_detected = detected
					continue

				if line.startswith("(") and line.endswith(")"):
					try:
						x, y, angle = map(float, line[1:-1].split(","))
					except ValueError:
						pass
					else:
						self.cybot_pos = (x, y, angle)
						continue

				self.data_stack.append(line.replace("\t", " "))
				print(self.data_stack[-1])

		self.cliff_detected = None

	def connect(self):
		self.cybot_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
		self.cybot_socket.connect((self.HOST, self.PORT))

		self.listener_thread = threading.Thread(target=self.receive_messages)
		self.listener_thread.daemon = True  # Allows thread to exit when main program closes
		self.listener_thread.start()

	def close(self):
		if self.cybot_socket:
			self.cybot_socket.close()

	def send(self, cmd:str):
		for c in cmd:
			self.handle_cmd(c)
			self.cybot_socket.send(c.encode())	

	def handle_cmd(self, cmd:str):

		if cmd == 'm' or cmd == 'z':
			self.map_listen = True

		elif cmd == 'h' and self.auto_mode:
			self.map_listen = True

		elif cmd == 't':
			self.auto_mode = not self.auto_mode

	def isAutoMode(self) -> bool:
		return self.auto_mode

	def shouldMapListen(self) -> bool:
		return self.map_listen

	def getDataStack(self) -> deque:
		return self.data_stack

	def getCyBotPos(self) -> tuple[float]:
		return self.cybot_pos


if __name__ == "__main__":

	cybot = CybotUART("192.168.1.1", 288)
	cybot.connect()

	print("Ready to send messages. Type your text and press Enter.")

	while True:
		try:
			user_in = input("> ")
			if user_in.lower() == 'exit':
				break

			for cmd in user_in:
				cybot.send(cmd)
			
		except (KeyboardInterrupt, BrokenPipeError):
			break

	cybot.close()
	print("Client shutdown cleanly.")
