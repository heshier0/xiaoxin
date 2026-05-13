#!/usr/bin/env python3
import tkinter as tk
from tkinter import filedialog, messagebox
from PIL import Image, ImageTk, ImageDraw
import os

class PGMEditor:
    def __init__(self, root):
        self.root = root
        self.root.title("PGM Editor - Draw & Erase")
        
        self.file_path = None
        self.image = None
        self.modified_image = None
        self.tk_image = None
        self.canvas = None
        
        self.tool = "draw"  # draw or erase
        self.brush_size = 5
        self.zoom_level = 1.0
        self.history = []  # Stack for undo functionality
        self.max_history = 20
        
        self.setup_ui()

    def setup_ui(self):
        # Toolbar
        toolbar = tk.Frame(self.root, pady=5)
        toolbar.pack(side=tk.TOP, fill=tk.X)
        
        btn_open = tk.Button(toolbar, text="Open PGM", command=self.load_image)
        btn_open.pack(side=tk.LEFT, padx=5)
        
        btn_save = tk.Button(toolbar, text="Save PGM", command=self.save_image)
        btn_save.pack(side=tk.LEFT, padx=5)
        
        btn_undo = tk.Button(toolbar, text="Undo (Ctrl+Z)", command=self.undo)
        btn_undo.pack(side=tk.LEFT, padx=5)
        
        tk.Label(toolbar, text="| Tool:").pack(side=tk.LEFT, padx=5)
        
        self.tool_var = tk.StringVar(value="draw")
        tk.Radiobutton(toolbar, text="Draw (Black)", variable=self.tool_var, value="draw", command=self.set_tool).pack(side=tk.LEFT)
        tk.Radiobutton(toolbar, text="Erase (White)", variable=self.tool_var, value="erase", command=self.set_tool).pack(side=tk.LEFT)
        
        tk.Label(toolbar, text="| Size:").pack(side=tk.LEFT, padx=5)
        self.size_scale = tk.Scale(toolbar, from_=1, to=50, orient=tk.HORIZONTAL, command=self.set_brush_size)
        self.size_scale.set(self.brush_size)
        self.size_scale.pack(side=tk.LEFT)

        tk.Label(toolbar, text="| Zoom:").pack(side=tk.LEFT, padx=5)
        self.zoom_scale = tk.Scale(toolbar, from_=0.1, to=10.0, resolution=0.1, orient=tk.HORIZONTAL, command=self.set_zoom)
        self.zoom_scale.set(self.zoom_level)
        self.zoom_scale.pack(side=tk.LEFT)
        
        # Canvas
        self.canvas_frame = tk.Frame(self.root)
        self.canvas_frame.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        
        self.canvas = tk.Canvas(self.canvas_frame, bg="gray", cursor="cross")
        self.canvas.pack(side=tk.TOP, fill=tk.BOTH, expand=True)
        
        # Scrollbars
        hbar = tk.Scrollbar(self.canvas_frame, orient=tk.HORIZONTAL, command=self.canvas.xview)
        hbar.pack(side=tk.BOTTOM, fill=tk.X)
        vbar = tk.Scrollbar(self.root, orient=tk.VERTICAL, command=self.canvas.yview)
        vbar.pack(side=tk.RIGHT, fill=tk.Y)
        
        self.canvas.config(xscrollcommand=hbar.set, yscrollcommand=vbar.set)
        
        # Bind events
        self.canvas.bind("<B1-Motion>", self.paint)
        self.canvas.bind("<Button-1>", self.start_paint)
        self.root.bind("<Control-z>", lambda event: self.undo())
        # Mouse wheel for zoom (Linux usually uses Button-4 and Button-5)
        self.canvas.bind("<Button-4>", self.on_mouse_wheel)
        self.canvas.bind("<Button-5>", self.on_mouse_wheel)
        self.canvas.bind("<Button-3>", self.start_pan)
        self.canvas.bind("<B3-Motion>", self.pan)

    def set_tool(self):
        self.tool = self.tool_var.get()

    def set_brush_size(self, size):
        self.brush_size = int(size)

    def set_zoom(self, zoom):
        self.zoom_level = float(zoom)
        self.display_image()

    def on_mouse_wheel(self, event):
        if event.num == 4: # Scroll Up
            new_zoom = min(10.0, self.zoom_level + 0.1)
        elif event.num == 5: # Scroll Down
            new_zoom = max(0.1, self.zoom_level - 0.1)
        else:
            return
        
        self.zoom_scale.set(new_zoom) # This triggers set_zoom

    def start_pan(self, event):
        self.canvas.scan_mark(event.x, event.y)

    def pan(self, event):
        self.canvas.scan_dragto(event.x, event.y, gain=1)

    def load_image(self):
        file_path = filedialog.askopenfilename(filetypes=[("PGM files", "*.pgm"), ("All files", "*.*")])
        if not file_path:
            return
            
        try:
            self.image = Image.open(file_path).convert("L")
            self.modified_image = self.image.copy()
            self.history = [] # Reset history on new image
            self.display_image()
            self.file_path = file_path
            self.root.title(f"PGM Editor - {os.path.basename(file_path)}")
        except Exception as e:
            messagebox.showerror("Error", f"Failed to open image: {e}")

    def save_history(self):
        # Save state for undo
        if self.modified_image:
            self.history.append(self.modified_image.copy())
            if len(self.history) > self.max_history:
                self.history.pop(0)

    def undo(self):
        if self.history:
            self.modified_image = self.history.pop()
            self.display_image()

    def display_image(self):
        if self.modified_image:
            width, height = self.modified_image.size
            new_size = (int(width * self.zoom_level), int(height * self.zoom_level))
            resized_image = self.modified_image.resize(new_size, Image.NEAREST)
            
            self.tk_image = ImageTk.PhotoImage(resized_image)
            self.canvas.delete("all")
            self.canvas.create_image(0, 0, anchor=tk.NW, image=self.tk_image)
            self.canvas.config(scrollregion=self.canvas.bbox(tk.ALL))

    def start_paint(self, event):
        self.save_history()
        self.paint(event)

    def paint(self, event):
        if not self.modified_image:
            return
            
        # Get canvas coordinates accounting for scrolling
        canvas_x = self.canvas.canvasx(event.x)
        canvas_y = self.canvas.canvasy(event.y)
        
        # Convert canvas coordinates back to image coordinates
        img_x = canvas_x / self.zoom_level
        img_y = canvas_y / self.zoom_level
        
        draw = ImageDraw.Draw(self.modified_image)
        color = 0 if self.tool == "draw" else 255
        
        r = self.brush_size
        # Changed to draw a square (rectangle with equal sides)
        draw.rectangle([img_x-r, img_y-r, img_x+r, img_y+r], fill=color, outline=color)
        
        self.display_image()

    def save_image(self):
        if not self.modified_image:
            return
            
        file_path = filedialog.asksaveasfilename(defaultextension=".pgm", filetypes=[("PGM files", "*.pgm")])
        if not file_path:
            return
            
        try:
            # PGM (P5 or P2)
            # PIL saves PGM as P5 (binary) by default if mode is 'L'
            self.modified_image.save(file_path)
            messagebox.showinfo("Success", f"Image saved to {file_path}")
        except Exception as e:
            messagebox.showerror("Error", f"Failed to save image: {e}")

if __name__ == "__main__":
    root = tk.Tk()
    app = PGMEditor(root)
    root.mainloop()
