# Designed with https://visualtkinter.com - paste this file into File > Import there to edit it visually
import tkinter as tk
from tkinter import ttk
import matplotlib.pyplot as plt
from matplotlib.figure import Figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
import numpy as np
from cybot_uart import CybotUART


class Application:
	def __init__(self, root):
		# Configure UI Root
		self.root = root
		root.title("Main")
		root.geometry("1000x700")
		root.update_idletasks()
		root.geometry(
			f"+{(root.winfo_screenwidth() - 1000) // 2}"
			f"+{(root.winfo_screenheight() - 700) // 2}"
		)

		self.cybot = CybotUART("192.168.1.1", 288)
		self.cybot.connect()

		self.title = tk.Label(root, text="SE8 Extended Mission", font=("Helvetica", 14, "bold"))
		self.title.place(x=300, y=10, width=400, height=30)

		self.modeBtn = tk.Button(root, text="Toggle Mode", command=self.toggleMode)
		self.modeBtn.place(x=85, y=630, width=170, height=30)

		self.modeState = tk.StringVar()
		self.modeState.set("Current Mode: MANUAL")

		self.modeText = tk.Label(root, textvariable=self.modeState)
		self.modeText.place(x=90, y=600, width=160, height=30)

		self.cliffState = tk.StringVar(value="Cliff status unavailable")
		self.cliffText = tk.Label(root, textvariable=self.cliffState)
		self.cliffText.place(x=70, y=570, width=200, height=30)
		self.update_cliff()

		# self.objectListTxt = tk.StringVar()
		# self.objectListTxt.set("")

		# self.objectList = tk.Label(root, textvariable=self.objectListTxt)
		# self.objectList.place(x=455, y=615, width=400, height=100)

		# Configure plot
		self.dataPlot = FigureCanvasTkAgg(Figure(figsize=(6.50, 5.50), dpi=100, layout="constrained"), master=root)
		self.ax = self.dataPlot.figure.add_subplot(111)

		self.ax.set_xticks(range(-3000, 3001, 1000))
		self.ax.set_yticks(range(-3000, 3001, 1000))
		
		self.ax.grid(True)
		# self.ax.set_title("", size=14, y=1.0, pad=-24) 

		self.s_plt = self.ax.plot([], [], color='#0000FF', linewidth=1.0, label='Sound Distance')
		self.ir_plt = self.ax.plot([], [], color='#FF0000', linewidth=1.0, label='IR Distance')
	
		self.cs_plt = self.ax.plot([], [], color='#00FF00', linewidth=3.0, label='Cleaned Sound Distance')
		self.cir_plt = self.ax.plot([], [], color="#00A29A", linewidth=3.0, label='Cleaned IR Distance')

		self.dataPlot.draw()
		self.dataPlot.get_tk_widget().place(x=330, y=130, width=650, height=550)

		self.obj_sizes = []
		self.obj_x_cords = []
		self.obj_y_cords = []

		self.root.after(1000, self.update_plot)

		self.forwardBtn = tk.Button(root, text="", command=self.on_forwardBtn)
		self.forwardBtn.place(x=140, y=180, width=60, height=60)
		root.bind("w", self.on_forwardBtn)

		self.leftBtn = tk.Button(root, text="", command=self.on_leftBtn)
		self.leftBtn.place(x=60, y=260, width=60, height=60)
		root.bind("a", self.on_leftBtn)

		self.rightBtn = tk.Button(root, text="", command=self.on_rightBtn)
		self.rightBtn.place(x=220, y=260, width=60, height=60)
		root.bind("d", self.on_rightBtn)

		self.backBtn = tk.Button(root, text="", command=self.on_backBtn)
		self.backBtn.place(x=140, y=340, width=60, height=60)
		root.bind("s", self.on_backBtn)

		self.mapBtn = tk.Button(root, text="Map", command=self.on_mapBtn)
		self.mapBtn.place(x=35, y=430, width=110, height=40)
		root.bind("m", self.on_mapBtn)

		self.posBtn = tk.Button(root, text="Q", command=self.on_posBtn)
		self.posBtn.place(x=140, y=260, width=60, height=60)

		self.homeBtn = tk.Button(root, text="Return Home", command=self.on_homeBtn)
		self.homeBtn.place(x=195, y=430, width=110, height=40)

		self.objMoveBtn = tk.Button(root, text="Move To Object", command=self.on_objMoveBtn)
		self.objMoveBtn.place(x=115, y=490, width=110, height=40)

	def on_forwardBtn(self, *args):
		self.cybot.send('w')

	def on_leftBtn(self, *args):
		self.cybot.send('a')

	def on_rightBtn(self, *args):
		self.cybot.send('d')

	def on_backBtn(self, *args):
		self.cybot.send('s')

	def on_mapBtn(self, *args):
		self.cybot.send('m')

	def on_posBtn(self):
		self.cybot.send('q')

	def on_homeBtn(self):
		self.cybot.send('r')

	def on_objMoveBtn(self):
		self.cybot.send('c')

	def toggleMode(self):
		if self.cybot.isAutoMode():
			self.modeState.set("Current Mode: MANUAL")
		else:
			self.modeState.set("Current Mode: AUTO")
		self.cybot.send('t')

	def update_cliff(self):
		detected = self.cybot.cliff_detected
		if detected is None:
			self.cliffState.set("Cliff status unavailable")
		elif detected:
			self.cliffState.set("Cliff detected")
		else:
			self.cliffState.set("No cliff detected")
		self.root.after(100, self.update_cliff)

	def update_plot(self):
		angle_degrees = []
		angle_radians = []
		s_dists = []
		ir_dists = []
		clean_s_dists = []
		clean_ir_dists = []
	
		trig_rads = []
	
		obj_degs = []
		obj_rads = []
		obj_dists = []
		
		rawStart = -1
		cleanStart = -1
		trigStart = -1
		objStart = -1
		objEnd = -1

		data_stack = self.cybot.getDataStack()
	
		for i in reversed(range(len(data_stack))):
			line = data_stack[i]
	
			if line == "** Cleaned data **":
				cleanStart = i
	
			elif line == "**Raw noisy sensor data**":
				rawStart = i
				break
	
			elif line[:7] == "Object#":
				objStart = i + 1
			
			elif line[:8] == "Smallest":
				objEnd = i
	
	
		if rawStart == -1 or cleanStart == -1 or objStart == -1 or objEnd == -1:
			self.root.after(1000, self.update_plot)
			return
		
		for i in range(rawStart + 2, cleanStart):
			data = data_stack[i].split()
			angle_degrees.append(float(data[0]))
			s_dists.append(float(data[1]))
			ir_dists.append(float(data[2]))
	
		# angle_degrees = np.array(angle_degrees)
		# angle_radians = (np.pi/180) * angle_degrees
	
		for i in range(cleanStart + 2, objStart - 2):
			data = data_stack[i].split()
			clean_s_dists.append(float(data[1]))
			clean_ir_dists.append(float(data[2]))

		for i in range(objStart, objEnd):
			data = data_stack[i].replace('\t', ' ').split()
			obj_degs.append(float(data[1]))
			obj_dists.append(float(data[2]))
			self.obj_sizes.append(float(data[4]))
			self.obj_x_cords.append(float(data[5]))
			self.obj_y_cords.append(float(data[6]))

		print(list(data_stack)[objStart:objEnd])

		# self.objectListTxt.set("\n".join(list(data_stack)[objStart-1:objEnd+1]))
		# self.objectList.tkraise()
	
		data_stack.clear()
	
	
		obj_degs = np.array(obj_degs)
		obj_rads = (np.pi/180) * obj_degs
	
		self.ax.clear()

		# self.s_plt.set_data(angle_radians, s_dists)
		# self.ir_plt.set_data(angle_radians, ir_dists)

		# self.cs_plt.set_data(angle_radians, clean_s_dists)
		# self.cir_plt.set_data(angle_radians, clean_ir_dists)

		# self.ax.plot(angle_radians, s_dists, color='#0000FF', linewidth=1.0, label='Sound Distance', zorder=1)
		# self.ax.plot(angle_radians, ir_dists, color='#FF0000', linewidth=1.0, label='IR Distance', zorder=2)
	
		# self.ax.plot(angle_radians, clean_s_dists, color='#00FF00', linewidth=3.0, label='Cleaned Sound Distance', zorder=3)
		# self.ax.plot(angle_radians, clean_ir_dists, color="#00A29A", linewidth=3.0, label='Cleaned IR Distance', zorder=4)

		# ax.plot(trig_rads, clean_s_dists, color="#C00ED4", linewidth=1.0, label='Trig Sound Distance')
		# ax.plot(trig_rads, clean_ir_dists, color="#D40E5D", linewidth=1.0, label='Trig IR Distance')


		# self.ax.scatter(0, 0, color="#3B0590", linewidth=17, label=f'CyBot', zorder=20)
		cybotX, cybotY, cybotA = self.cybot.getCyBotPos()
		self.ax.add_patch(plt.Circle((int(cybotX), int(cybotY)), radius=170, color='#3B0590', fill=True, linewidth=2, zorder=20))
	
		for i in range(len(self.obj_x_cords)):
			self.ax.add_patch(plt.Circle((self.obj_x_cords[i], self.obj_y_cords[i]), radius=self.obj_sizes[i]*10, color="#000000", fill=True, zorder=10))

		self.ax.set_aspect('equal')

		self.ax.set_xticks(range(-3000, 3001, 1000))
		self.ax.set_yticks(range(-3000, 3001, 1000))
		
		self.ax.grid(True)

		self.dataPlot.draw()
		
		self.root.after(1000, self.update_plot)


if __name__ == "__main__":
	root = tk.Tk()
	app = Application(root)
	root.mainloop()
