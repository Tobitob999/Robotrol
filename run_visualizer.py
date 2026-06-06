"""PyInstaller entry-point for the RoboSim 3D visualizer — do not run directly.
Use: python robotrol/visualizer/robosim.py
"""
import tkinter as tk
from robotrol.visualizer.robosim import VisualizerApp

if __name__ == "__main__":
    root = tk.Tk()
    root.title("RoboSim Control Center")
    root.attributes("-topmost", True)
    root.geometry("750x550+1150+70")
    app = VisualizerApp(root)
    root.mainloop()
